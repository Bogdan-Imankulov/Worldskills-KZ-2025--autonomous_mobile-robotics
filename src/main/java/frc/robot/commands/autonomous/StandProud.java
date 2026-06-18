package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.Constants;
import frc.robot.enums.MotorDirection;
import frc.robot.enums.StandProudMode;
import frc.robot.utils.GeometryUtils;
import frc.robot.utils.PIDRegulator;

import java.util.ArrayDeque;

import static frc.robot.RobotContainer.*;

/**
 * Turns or aligns the robot in place. Supports several modes (see {@link StandProudMode}):
 * by navx angle (primary), by encoder, by side sensors, or for a fixed time. Use the static factory
 * methods to construct instances.
 */
public class StandProud extends CommandBase {

    private final StandProudMode mode;
    private final int speed;
    private final PIDRegulator sensorsPid = new PIDRegulator(0.605, 0.01, 0.104);
    private final ArrayDeque<Double> errorCache = new ArrayDeque<>();
    private final ArrayDeque<Double> pidCache = new ArrayDeque<>();
    // NAVX
    private double angle;
    private MotorDirection direction;
    private boolean oneWheel = false;
    private boolean shouldLeadForward = false;
    // ENCODER
    private double targetEncFullRotation;
    private boolean addedEncBase = false;
    // TIME
    private double totalTime; // seconds
    private double currentTime = 0.0;
    // common
    private boolean isFinished = false;
    private double startAngle;

    private StandProud(StandProudMode mode, int speed) {
        this.mode = mode;
        this.speed = speed;
        addRequirements(titan);
        switch (mode) {
            case BY_NAVX:
                addRequirements(navx);
            case BY_SENSORS:
                addRequirements(sensors);
            case BY_TIME:
            case BY_ENCODER:
                break;
        }
        SmartDashboard.putData("StandProudPid", sensorsPid);
    }

    // BY_NAVX
    private StandProud(int speed, double angle, @SuppressWarnings("unused") char navxMarker) {
        this(StandProudMode.BY_NAVX, speed);
        this.angle = angle;
        this.direction = this.angle >= 0 ? MotorDirection.TURNLEFT : MotorDirection.TURNRIGHT;
        navx.resetRotationZ();
    }

    // BY_NAVX, single wheel
    public StandProud(int speed, int angle, boolean shouldLeadForward) {
        this(StandProudMode.BY_NAVX, shouldLeadForward ? speed : -speed);
        setFieldsNavxOneWheel(angle, shouldLeadForward);
    }

    private StandProud(int angle, boolean shouldLeadForward) {
        this(StandProudMode.BY_NAVX, shouldLeadForward ? Constants.MIN_TURN_SPEED : -Constants.MIN_TURN_SPEED);
        setFieldsNavxOneWheel(angle, shouldLeadForward);
    }

    // BY_ENCODER
    private StandProud(int speed, double targetEncFullRotation, MotorDirection direction, @SuppressWarnings("unused") boolean encMarker) {
        this(StandProudMode.BY_ENCODER, speed);
        this.targetEncFullRotation = targetEncFullRotation;
        switch (direction) {
            case FORWARD:
            case BACKWARD:
                this.isFinished = true;
                throw new IllegalArgumentException("Direction must be TURNLEFT (LEFT) or TURNRIGHT (RIGHT)");
        }
        this.direction = direction;
    }

    // BY_TIME
    private StandProud(int speed, double seconds, MotorDirection direction, @SuppressWarnings("unused") int timeMarker) {
        this(StandProudMode.BY_TIME, speed);
        this.totalTime = seconds;
        this.direction = direction;
    }

    // BY_SENSORS
    private StandProud(MotorDirection direction, @SuppressWarnings("unused") short sensorsMarker) {
        this(StandProudMode.BY_SENSORS, 0);
        this.direction = direction;
        if (direction != MotorDirection.BACKWARD && direction != MotorDirection.FORWARD) {
            isFinished = true;
            throw new IllegalArgumentException("Direction must be BACKWARD or FORWARD");
        }
    }

    public static StandProud byNavx(int speed, double angle) {
        return new StandProud(Math.abs(speed), angle, 'N');
    }

    public static StandProud byNavx(double angle) {
        return new StandProud(Constants.MIN_TURN_SPEED, angle, 'N');
    }

    public static StandProud byEnc(int speed, double targetEncFullRotation, MotorDirection direction) {
        return new StandProud(speed, targetEncFullRotation, direction, true);
    }

    public static StandProud bySensors(MotorDirection direction) {
        return new StandProud(direction, (short) 0);
    }

    public static StandProud byTime(int speed, double seconds, MotorDirection direction) {
        return new StandProud(speed, seconds, direction, 0);
    }

    public static Command byNavxOneWheel(int angle, boolean shouldLeadForward) {
        return new StandProud(angle, shouldLeadForward);
    }

    public static Command byNavxOneWheel(int speed, int angle, boolean shouldLeadForward) {
        return new StandProud(Math.abs(speed), angle, shouldLeadForward);
    }

    private void setFieldsNavxOneWheel(int angle, boolean shouldLeadForward) {
        this.angle = angle;
        this.oneWheel = true;
        this.shouldLeadForward = shouldLeadForward;
    }

    @Override
    public void execute() {
        if (!controls.getAutoExec()) {
            titan.stopDrive();
            return;
        }
        switch (mode) {
            case BY_NAVX:
                execByNavx();
                break;
            case BY_ENCODER:
                execByEnc();
                break;
            case BY_TIME:
                execByTime();
                break;
            case BY_SENSORS:
                execBySensors();
                break;
        }
    }

    private void execBySensors() {
        // Heading error from the two side distances (normalized) on the active face.
        if (errorCache.size() > 20) {
            errorCache.removeLast();
        }
        if (pidCache.size() > 20) {
            pidCache.removeLast();
        }
        int rightDistance = 0;
        int leftDistance = 0;
        switch (direction) {
            case FORWARD:
                rightDistance = (int) sensors.getFrontSharpDistance();
                leftDistance = (int) sensors.getFrontSonicDistance();
                break;
            case BACKWARD:
                rightDistance = (int) sensors.getBackSharpDistance();
                leftDistance = (int) sensors.getBackSonicDistance();
                break;
        }

        double error = GeometryUtils.calculateSideAngle(18, leftDistance, rightDistance);
        double pidValue = sensorsPid.calculatePID(0, error);
        errorCache.addFirst(error);
        pidCache.addFirst(pidValue);
        titan.drive(speed, pidValue, direction);

        double errorCacheMedian = errorCache.stream().mapToDouble(Double::doubleValue).sorted().skip(errorCache.size() / 2).findFirst().getAsDouble();
        double errorAvg = errorCache.stream().mapToDouble(Double::doubleValue).sum();
        errorAvg /= errorCache.size();

        double pidCacheMedian = pidCache.stream().mapToDouble(Double::doubleValue).sorted().skip(pidCache.size() / 2).findFirst().getAsDouble();
        double pidAvg = pidCache.stream().mapToDouble(Double::doubleValue).sum();
        pidAvg /= pidCache.size();

        isFinished = Math.abs(errorCacheMedian) < 3 && Math.abs(errorAvg) < 3 && Math.abs(pidCacheMedian) < 7 && Math.abs(pidAvg) < 7;
    }

    private void execByNavx() {
        // Current yaw, always in [-180, 180].
        double rotation = navx.getRotationZ();

        // Remaining angle to the target, accounting for the ±180 wraparound.
        double angleRemaining = getShortestAngleDifference(rotation, angle);

        // Target reached (dead band to prevent oscillation).
        if (Math.abs(angleRemaining) <= Constants.STAND_PROUD_DEAD_BAND) {
            titan.stopDrive();
            isFinished = true;
            log(String.format("[StandProud] Target reached! Final error: %.2f", angleRemaining));
            return;
        }

        // Angle traveled so far from the start, used by the speed profile.
        double angleTraveled = getShortestAngleDifference(rotation, startAngle);
        double outputSpeed = calculateOutputSpeed(angleTraveled);

        // Direction is decided every iteration: angleRemaining > 0 => target is to the left
        // (turn left), < 0 => target is to the right (turn right). This handles the ±180 wrap.
        MotorDirection currentDirection;
        if (angleRemaining > 0) {
            if (oneWheel) {
                if (shouldLeadForward) {
                    currentDirection = MotorDirection.SOLO_MOTOR_RIGHT;
                } else {
                    currentDirection = MotorDirection.SOLO_MOTOR_LEFT;
                    outputSpeed *= -1;
                }
            } else {
                currentDirection = MotorDirection.TURNLEFT;
            }
        } else {
            if (oneWheel) {
                if (shouldLeadForward) {
                    currentDirection = MotorDirection.SOLO_MOTOR_LEFT;
                } else {
                    currentDirection = MotorDirection.SOLO_MOTOR_RIGHT;
                    outputSpeed *= -1;
                }
            } else {
                currentDirection = MotorDirection.TURNRIGHT;
            }
        }

        titan.drive(outputSpeed, currentDirection);
    }

    private double calculateOutputSpeed(double angleTraveled) {
        double progress = Math.abs(angleTraveled) / Math.abs(angle);
        progress = Math.max(0, Math.min(1, progress)); // clamp to [0, 1]

        // Parabolic speed profile: slow at the start and end, fast in the middle.
        double speedMultiplier = -4 * Math.pow(progress - 0.5, 2) + 1;

        double inputSpeed = Math.abs(speed);
        return Constants.MIN_TURN_SPEED + (inputSpeed - Constants.MIN_TURN_SPEED) * speedMultiplier;
    }

    /**
     * Returns the shortest signed difference between two angles, handling the ±180 wraparound.
     * Examples: (170, -170) = 20; (-170, 170) = -20; (10, 350) = -20.
     */
    private double getShortestAngleDifference(double targetAngle, double currentAngle) {
        double diff = targetAngle - currentAngle;
        return normalizeAngle(diff);
    }

    /** Normalizes an angle into [-180, 180] (matching getYaw()). */
    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private void execByEnc() {
        if (!addedEncBase) {
            targetEncFullRotation += titan.calculateCommonEnc(direction);
            addedEncBase = true;
        }
        double commonEnc = titan.calculateCommonEnc(direction);
        double remaining = targetEncFullRotation - commonEnc;
        if (remaining <= 0) {
            titan.stopDrive();
            isFinished = true;
            return;
        }
        titan.drive(speed, direction);
    }

    private void execByTime() {
        double deltaTime = 0.02; // seconds per tick
        currentTime += deltaTime;
        titan.drive(speed, direction);
        if (currentTime >= totalTime) {
            titan.stopDrive();
            isFinished = true;
        }
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }

    @Override
    public void end(boolean interrupted) {
        log("[" + this.getClass().getSimpleName() + "] Command ended. Interrupted: " + interrupted);
    }

    @Override
    public void initialize() {
        navx.resetRotationZ();
        this.startAngle = navx.getRotationZ();
    }
}
