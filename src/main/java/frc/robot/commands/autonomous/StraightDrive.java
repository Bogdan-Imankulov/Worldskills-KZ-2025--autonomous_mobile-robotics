package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.Constants;
import frc.robot.enums.MotorDirection;
import frc.robot.enums.StraightDriveMode;
import frc.robot.utils.PIDRegulator;

import static frc.robot.RobotContainer.*;

/**
 * General-purpose straight/holonomic driving command. A single class covers many
 * modes (see {@link StraightDriveMode}): heading held by navx (primary) or distance held by
 * lidar, stopping by encoder or by distance, optional S-curve speed ramp, and
 * optional holonomic motion. Use the static factory methods to construct instances.
 */
public class StraightDrive extends CommandBase {

    private final StraightDriveMode mode;

    private final int speed;
    private final MotorDirection direction;
    private final PIDRegulator navxPid = new PIDRegulator(-2.5, 0.01, 1);
    private final PIDRegulator lidarPid = new PIDRegulator(0.17, 0.002, 0.7);
    private final PIDRegulator holonomicLidarPid = new PIDRegulator(0.075, 0, 0.14);
    private final PIDRegulator holonomicNavxPid = new PIDRegulator(-1.65, 0.003, 0.32);
    private final Timer timer = new Timer();
    private boolean isGoingFarther;
    private double stopDistance = 0;
    // Common encoder end condition.
    private double targetEncFullRotation;
    // LIDAR mode.
    private double offset;
    private int angle;
    // NAVX mode.
    private double targetAngle;
    private boolean isFinished = false;
    private int stopAngle;
    private double progress;
    private int targetSpeed;
    private double stopScurveDistance;
    private double stopScurveEncFullRotation;
    private double startingCommonEnc;
    private int holonomicAngle = 0;
    private boolean startedTimer = false;

    private StraightDrive(StraightDriveMode mode, int speed, double targetEncFullRotation, MotorDirection direction) {
        this.mode = mode;
        this.speed = speed;
        this.direction = direction;
        this.targetEncFullRotation = targetEncFullRotation;
        switch (mode) {
            case NAVX_ENC:
            case NAVX_DISTANCE:
            case NAVX_DISTANCE_SCURVE:
            case NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_ENC:
            case HOLONOMIC_NAVX_DISTANCE:
            case HOLONOMIC_NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_DISTANCE_SCURVE:
                addRequirements(navx);
                SmartDashboard.putData("[Straight Drive] navxPid", navxPid);
                break;
            case LIDAR_ENC:
            case LIDAR_DISTANCE:
            case LIDAR_DISTANCE_SCURVE:
            case LIDAR_ENC_SCURVE:
            case HOLONOMIC_LIDAR_DISTANCE:
            case HOLONOMIC_LIDAR_DISTANCE_SCURVE:
            case HOLONOMIC_LIDAR_ENC:
            case HOLONOMIC_LIDAR_ENC_SCURVE:
                addRequirements(lidar);
                SmartDashboard.putData("[Straight Drive] lidarPid", lidarPid);
                break;
            default:
                break;
        }
        addRequirements(titan);
    }

    // NAVX heading, stop on encoder.
    private StraightDrive(int speed, double targetEncFullRotation, MotorDirection direction) {
        this(StraightDriveMode.NAVX_ENC, speed, targetEncFullRotation, direction);
    }

    // Current lidar angle, stop on encoder.
    private StraightDrive(int speed, double targetEncFullRotation, MotorDirection direction, int angle) {
        this(StraightDriveMode.LIDAR_ENC, speed, targetEncFullRotation, direction);
        this.angle = angle;
        this.offset = -1;
    }

    // Current lidar, stop on distance.
    public StraightDrive(int speed, int angle, int stopAngle, double stopDistance, MotorDirection direction, boolean isGoingFarther) {
        this(StraightDriveMode.LIDAR_DISTANCE, speed, 0.0, direction);
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.angle = angle;
        this.isGoingFarther = isGoingFarther;
        this.offset = -1;
    }

    // NAVX heading, stop on distance.
    public StraightDrive(int speed, int stopAngle, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        this(StraightDriveMode.NAVX_DISTANCE, speed, 0.0, direction);
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.isGoingFarther = isGoingFarther;
    }

    // NAVX encoder with S-curve.
    public StraightDrive(int startSpeed, int targetSpeed, double stopScurveEncFullRotation, double targetEncFullRotation, MotorDirection direction) {
        this(StraightDriveMode.NAVX_ENC_SCURVE, startSpeed, targetEncFullRotation, direction);
        this.stopScurveEncFullRotation = stopScurveEncFullRotation;
        this.targetSpeed = targetSpeed;
    }

    // NAVX distance with S-curve.
    public StraightDrive(int startSpeed, int targetSpeed, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        this(StraightDriveMode.NAVX_DISTANCE_SCURVE, startSpeed, 0.0, direction);
        this.isGoingFarther = isGoingFarther;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.targetSpeed = targetSpeed;
        this.stopScurveDistance = stopScurveDistance;
    }

    // Current lidar encoder with S-curve.
    public StraightDrive(int startSpeed, int targetSpeed, int angle, double stopScurveEncFullRotation, double targetEncFullRotation, MotorDirection direction) {
        this(StraightDriveMode.LIDAR_ENC_SCURVE, startSpeed, targetEncFullRotation, direction);
        this.stopScurveEncFullRotation = stopScurveEncFullRotation;
        this.targetSpeed = targetSpeed;
        this.angle = angle;
        this.offset = -1;
    }

    // Current lidar distance with S-curve.
    public StraightDrive(int startSpeed, int targetSpeed, int angle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        this(StraightDriveMode.LIDAR_DISTANCE_SCURVE, startSpeed, 0.0, direction);
        this.angle = angle;
        this.isGoingFarther = isGoingFarther;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.targetSpeed = targetSpeed;
        this.stopScurveDistance = stopScurveDistance;
    }

    // ==================== HOLONOMIC CONSTRUCTORS ====================

    // HOLONOMIC NAVX ENC: move at an angle, stop on encoder, stabilize heading with navx.
    private StraightDrive(int speed, int holonomicAngle, double targetEncFullRotation, boolean holonomicNavx) {
        this(StraightDriveMode.HOLONOMIC_NAVX_ENC, speed, targetEncFullRotation, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
    }

    // HOLONOMIC NAVX DISTANCE: move at an angle, stop on lidar distance, stabilize heading with navx.
    private StraightDrive(int speed, int holonomicAngle, int stopAngle, double stopDistance, boolean isGoingFarther, boolean holonomicNavx) {
        this(StraightDriveMode.HOLONOMIC_NAVX_DISTANCE, speed, 0.0, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.isGoingFarther = isGoingFarther;
    }

    // HOLONOMIC LIDAR ENC: move at an angle, correct distance with lidar, stop on encoder.
    private StraightDrive(int speed, int holonomicAngle, int lidarAngle, double targetEncFullRotation, boolean holonomicLidar) {
        this(StraightDriveMode.HOLONOMIC_LIDAR_ENC, speed, targetEncFullRotation, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.angle = lidarAngle;
        this.offset = -1; // current value is taken in initialize()
    }

    // HOLONOMIC LIDAR DISTANCE: move at an angle, correct distance with lidar, stop on distance.
    private StraightDrive(int speed, int holonomicAngle, int lidarAngle, int stopAngle, double stopDistance, boolean isGoingFarther, boolean holonomicLidar) {
        this(StraightDriveMode.HOLONOMIC_LIDAR_DISTANCE, speed, 0.0, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.angle = lidarAngle;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.isGoingFarther = isGoingFarther;
        this.offset = -1;
    }

    // HOLONOMIC NAVX ENC SCURVE: move at an angle with a smooth ramp, stabilize heading with navx.
    private StraightDrive(int startSpeed, int targetSpeed, int holonomicAngle, double stopScurveEncFullRotation, double targetEncFullRotation, boolean holonomicNavx, boolean scurve) {
        this(StraightDriveMode.HOLONOMIC_NAVX_ENC_SCURVE, startSpeed, targetEncFullRotation, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.stopScurveEncFullRotation = stopScurveEncFullRotation;
        this.targetSpeed = targetSpeed;
    }

    // HOLONOMIC NAVX DISTANCE SCURVE: move at an angle with a smooth ramp, stop on distance.
    private StraightDrive(int startSpeed, int targetSpeed, int holonomicAngle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, boolean holonomicNavx, boolean scurve) {
        this(StraightDriveMode.HOLONOMIC_NAVX_DISTANCE_SCURVE, startSpeed, 0.0, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.stopScurveDistance = stopScurveDistance;
        this.isGoingFarther = isGoingFarther;
        this.targetSpeed = targetSpeed;
    }

    // HOLONOMIC LIDAR ENC SCURVE: move at an angle, lidar distance correction, smooth ramp.
    private StraightDrive(int startSpeed, int targetSpeed, int holonomicAngle, int lidarAngle, double stopScurveEncFullRotation, double targetEncFullRotation, boolean holonomicLidar, boolean scurve) {
        this(StraightDriveMode.HOLONOMIC_LIDAR_ENC_SCURVE, startSpeed, targetEncFullRotation, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.angle = lidarAngle;
        this.stopScurveEncFullRotation = stopScurveEncFullRotation;
        this.targetSpeed = targetSpeed;
        this.offset = -1;
    }

    // HOLONOMIC LIDAR DISTANCE SCURVE: move at an angle, lidar distance correction, smooth ramp, stop on distance.
    private StraightDrive(int startSpeed, int targetSpeed, int holonomicAngle, int lidarAngle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, boolean holonomicLidar, boolean scurve) {
        this(StraightDriveMode.HOLONOMIC_LIDAR_DISTANCE_SCURVE, startSpeed, 0.0, MotorDirection.ALL_WHEELS);
        this.holonomicAngle = holonomicAngle;
        this.angle = lidarAngle;
        this.stopAngle = stopAngle;
        this.stopDistance = stopDistance;
        this.stopScurveDistance = stopScurveDistance;
        this.isGoingFarther = isGoingFarther;
        this.targetSpeed = targetSpeed;
        this.offset = -1;
    }

    // ==================== FACTORY METHODS ====================

    public static Command lidarEnc(int speed, double targetEncFullRotation, MotorDirection direction, int angle) {
        return new StraightDrive(speed, targetEncFullRotation, direction, angle);
    }

    public static Command lidarDistance(int speed, int angle, int stopAngle, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        return new StraightDrive(speed, angle, stopAngle, stopDistance, direction, isGoingFarther);
    }

    public static StraightDrive navxEnc(int speed, double targetEncFullRotation, MotorDirection direction) {
        return new StraightDrive(speed, targetEncFullRotation, direction);
    }

    public static StraightDrive navxDistance(int speed, int stopAngle, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        return new StraightDrive(speed, stopAngle, stopDistance, isGoingFarther, direction);
    }

    public static StraightDrive navxEncScurve(int startSpeed, int targetSpeed, double stopScurveEncFullRotation, double targetEncFullRotation, MotorDirection direction) {
        return new StraightDrive(startSpeed, targetSpeed, stopScurveEncFullRotation, targetEncFullRotation, direction);
    }

    public static StraightDrive lidarEncScurve(int startSpeed, int targetSpeed, int angle, double stopScurveEncFullRotation, double targetEncFullRotation, MotorDirection direction) {
        return new StraightDrive(startSpeed, targetSpeed, angle, stopScurveEncFullRotation, targetEncFullRotation, direction);
    }

    public static StraightDrive lidarDistanceScurve(int startSpeed, int targetSpeed, int angle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        return new StraightDrive(startSpeed, targetSpeed, angle, stopAngle, stopScurveDistance, stopDistance, isGoingFarther, direction);
    }

    public static StraightDrive navxDistanceScurve(int startSpeed, int targetSpeed, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther, MotorDirection direction) {
        return new StraightDrive(startSpeed, targetSpeed, stopAngle, stopScurveDistance, stopDistance, isGoingFarther, direction);
    }

    /**
     * Holonomic motion at a given angle, stop on encoder, heading stabilized by navx.
     *
     * @param speed                 speed 0-100
     * @param holonomicAngle        movement angle in the math coordinate system
     *                              (0 = right, 90 = forward, 180 = left, 270 = back)
     * @param targetEncFullRotation target encoder value (full rotations)
     */
    public static StraightDrive holonomicNavxEnc(int speed, int holonomicAngle, double targetEncFullRotation) {
        return new StraightDrive(speed, holonomicAngle, targetEncFullRotation, true);
    }

    /**
     * Holonomic motion at a given angle, stop on lidar distance, heading stabilized by navx.
     *
     * @param speed          speed 0-100
     * @param holonomicAngle movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param stopAngle      lidar angle used to measure the stop distance
     * @param stopDistance   stop distance (mm)
     * @param isGoingFarther true when moving away from the obstacle, false when approaching
     */
    public static StraightDrive holonomicNavxDistance(int speed, int holonomicAngle, int stopAngle, double stopDistance, boolean isGoingFarther) {
        return new StraightDrive(speed, holonomicAngle, stopAngle, stopDistance, isGoingFarther, true);
    }

    /**
     * Holonomic motion at a given angle, lidar distance correction, stop on encoder.
     *
     * @param speed                 speed 0-100
     * @param holonomicAngle        movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param lidarAngle            lidar angle used to hold distance from the wall
     * @param targetEncFullRotation target encoder value
     */
    public static StraightDrive holonomicLidarEnc(int speed, int holonomicAngle, int lidarAngle, double targetEncFullRotation) {
        return new StraightDrive(speed, holonomicAngle, lidarAngle, targetEncFullRotation, true);
    }

    /**
     * Holonomic motion at a given angle, lidar distance correction, stop on distance.
     *
     * @param speed          speed 0-100
     * @param holonomicAngle movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param lidarAngle     lidar angle used to hold distance from the wall (correction)
     * @param stopAngle      lidar angle used to measure the stop distance
     * @param stopDistance   stop distance (mm)
     * @param isGoingFarther true when moving away, false when approaching
     */
    public static StraightDrive holonomicLidarDistance(int speed, int holonomicAngle, int lidarAngle, int stopAngle, double stopDistance, boolean isGoingFarther) {
        return new StraightDrive(speed, holonomicAngle, lidarAngle, stopAngle, stopDistance, isGoingFarther, true);
    }

    /**
     * Holonomic motion with a smooth (S-curve) ramp, heading stabilized by navx, stop on encoder.
     *
     * @param startSpeed                start speed
     * @param targetSpeed               final speed
     * @param holonomicAngle            movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param stopScurveEncFullRotation encoder at which speed reaches targetSpeed
     * @param targetEncFullRotation     final encoder (stop)
     */
    public static StraightDrive holonomicNavxEncScurve(int startSpeed, int targetSpeed, int holonomicAngle, double stopScurveEncFullRotation, double targetEncFullRotation) {
        return new StraightDrive(startSpeed, targetSpeed, holonomicAngle, stopScurveEncFullRotation, targetEncFullRotation, true, true);
    }

    /**
     * Holonomic motion with a smooth (S-curve) ramp, heading stabilized by navx, stop on distance.
     *
     * @param startSpeed         start speed
     * @param targetSpeed        final speed
     * @param holonomicAngle     movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param stopAngle          lidar angle used to measure the stop distance
     * @param stopScurveDistance distance at which speed reaches targetSpeed
     * @param stopDistance       final distance (stop)
     * @param isGoingFarther     true when moving away, false when approaching
     */
    public static StraightDrive holonomicNavxDistanceScurve(int startSpeed, int targetSpeed, int holonomicAngle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther) {
        return new StraightDrive(startSpeed, targetSpeed, holonomicAngle, stopAngle, stopScurveDistance, stopDistance, isGoingFarther, true, true);
    }

    /**
     * Holonomic motion with a smooth ramp, lidar distance correction, stop on encoder.
     *
     * @param startSpeed                start speed
     * @param targetSpeed               final speed
     * @param holonomicAngle            movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param lidarAngle                lidar angle used to hold distance from the wall
     * @param stopScurveEncFullRotation ramp encoder
     * @param targetEncFullRotation     final encoder
     */
    public static StraightDrive holonomicLidarEncScurve(int startSpeed, int targetSpeed, int holonomicAngle, int lidarAngle, double stopScurveEncFullRotation, double targetEncFullRotation) {
        return new StraightDrive(startSpeed, targetSpeed, holonomicAngle, lidarAngle, stopScurveEncFullRotation, targetEncFullRotation, true, true);
    }

    /**
     * Holonomic motion with a smooth ramp, lidar distance correction, stop on distance.
     *
     * @param startSpeed         start speed
     * @param targetSpeed        final speed
     * @param holonomicAngle     movement angle (math system: 0=right, 90=forward, 180=left, 270=back)
     * @param lidarAngle         lidar angle used to hold distance from the wall (correction)
     * @param stopAngle          lidar angle used to measure the stop distance
     * @param stopScurveDistance ramp distance
     * @param stopDistance       final distance
     * @param isGoingFarther     true when moving away, false when approaching
     */
    public static StraightDrive holonomicLidarDistanceScurve(int startSpeed, int targetSpeed, int holonomicAngle, int lidarAngle, int stopAngle, double stopScurveDistance, double stopDistance, boolean isGoingFarther) {
        return new StraightDrive(startSpeed, targetSpeed, holonomicAngle, lidarAngle, stopAngle, stopScurveDistance, stopDistance, isGoingFarther, true, true);
    }

    private static double sCurve(double x) {
        // 3x^2 - 2x^3
        x = clamp01(x);
        return 3 * x * x - 2 * x * x * x;
    }

    private static double clamp01(double x) {
        if (x < 0) return 0;
        if (x > 1) return 1;
        return x;
    }

    @Override
    public void initialize() {
        isFinished = false;
        startingCommonEnc = titan.calculateCommonEnc(direction);
        targetAngle = 0;

        switch (mode) {
            case NAVX_ENC_SCURVE:
            case LIDAR_ENC_SCURVE:
            case NAVX_DISTANCE_SCURVE:
            case LIDAR_DISTANCE_SCURVE:
            case HOLONOMIC_NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_DISTANCE_SCURVE:
            case HOLONOMIC_LIDAR_ENC_SCURVE:
            case HOLONOMIC_LIDAR_DISTANCE_SCURVE:
                stopScurveEncFullRotation += titan.calculateCommonEnc(direction);
                break;
            default:
                break;
        }
        switch (mode) {
            case LIDAR_ENC:
            case LIDAR_DISTANCE:
            case LIDAR_DISTANCE_SCURVE:
            case LIDAR_ENC_SCURVE:
            case HOLONOMIC_LIDAR_ENC:
            case HOLONOMIC_LIDAR_DISTANCE:
            case HOLONOMIC_LIDAR_ENC_SCURVE:
            case HOLONOMIC_LIDAR_DISTANCE_SCURVE:
                offset = lidar.distance(angle);
                break;
            case NAVX_ENC:
            case NAVX_DISTANCE:
            case NAVX_DISTANCE_SCURVE:
            case NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_ENC:
            case HOLONOMIC_NAVX_DISTANCE:
            case HOLONOMIC_NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_DISTANCE_SCURVE:
                navx.resetRotationZ();
                break;
            default:
                break;
        }

        this.targetEncFullRotation += titan.calculateCommonEnc(direction);
    }

    @Override
    public void execute() {
        if (!controls.getAutoExec()) {
            titan.stopDrive();
            return;
        }
        double outputSpeed = speed;
        double commonEnc = titan.calculateCommonEnc(direction);
        boolean finishCondition = false;
        switch (mode) {
            case LIDAR_DISTANCE:
            case NAVX_DISTANCE:
            case NAVX_DISTANCE_SCURVE:
            case LIDAR_DISTANCE_SCURVE:
            case HOLONOMIC_NAVX_DISTANCE:
            case HOLONOMIC_LIDAR_DISTANCE:
            case HOLONOMIC_NAVX_DISTANCE_SCURVE:
            case HOLONOMIC_LIDAR_DISTANCE_SCURVE:
                double distance = lidar.distance(stopAngle);
                if (distance < 0) {
                    return;
                }

                if (mode == StraightDriveMode.NAVX_DISTANCE_SCURVE ||
                        mode == StraightDriveMode.LIDAR_DISTANCE_SCURVE ||
                        mode == StraightDriveMode.HOLONOMIC_NAVX_DISTANCE_SCURVE ||
                        mode == StraightDriveMode.HOLONOMIC_LIDAR_DISTANCE_SCURVE) {
                    double normal = isGoingFarther ? distance / stopScurveDistance : (stopScurveDistance) / (distance);
                    double s = sCurve(normal);
                    outputSpeed = speed + (targetSpeed - speed) * s;
                }
                progress = distance / stopDistance;
                finishCondition = isGoingFarther ? distance >= stopDistance : distance <= stopDistance;

                break;

            case NAVX_ENC:
            case LIDAR_ENC:
            case LIDAR_ENC_SCURVE:
            case NAVX_ENC_SCURVE:
            case HOLONOMIC_NAVX_ENC:
            case HOLONOMIC_LIDAR_ENC:
            case HOLONOMIC_NAVX_ENC_SCURVE:
            case HOLONOMIC_LIDAR_ENC_SCURVE:
            default:
                if (mode == StraightDriveMode.NAVX_ENC_SCURVE ||
                        mode == StraightDriveMode.LIDAR_ENC_SCURVE ||
                        mode == StraightDriveMode.HOLONOMIC_NAVX_ENC_SCURVE ||
                        mode == StraightDriveMode.HOLONOMIC_LIDAR_ENC_SCURVE) {
                    double normal = (commonEnc - startingCommonEnc) / (stopScurveEncFullRotation - startingCommonEnc);
                    double s = sCurve(normal);
                    outputSpeed = speed + (targetSpeed - speed) * s;
                }
                progress = (targetEncFullRotation - commonEnc) / (targetEncFullRotation);
                if (commonEnc >= targetEncFullRotation) {
                    finishCondition = true;
                }
                break;
        }

        if (finishCondition) {
            if (mode.toString().toUpperCase().contains("NAVX")) {
                if (!startedTimer) {
                    timer.start();
                    startedTimer = true;
                }
                standProud();
            } else {
                isFinished = true;
            }
            return;
        }

        // Pick the control method based on the mode.
        if (!startedTimer) {
            switch (mode) {
                case HOLONOMIC_NAVX_ENC:
                case HOLONOMIC_NAVX_DISTANCE:
                case HOLONOMIC_NAVX_ENC_SCURVE:
                case HOLONOMIC_NAVX_DISTANCE_SCURVE:
                    execHolonomicNavx(outputSpeed);
                    break;
                case HOLONOMIC_LIDAR_ENC:
                case HOLONOMIC_LIDAR_DISTANCE:
                case HOLONOMIC_LIDAR_ENC_SCURVE:
                case HOLONOMIC_LIDAR_DISTANCE_SCURVE:
                    execHolonomicLidar(outputSpeed);
                    break;
                case LIDAR_ENC:
                case LIDAR_ENC_SCURVE:
                case LIDAR_DISTANCE_SCURVE:
                case LIDAR_DISTANCE:
                    execLidar(outputSpeed);
                    break;
                case NAVX_DISTANCE:
                case NAVX_ENC:
                case NAVX_ENC_SCURVE:
                case NAVX_DISTANCE_SCURVE:
                    execNavxDrive(outputSpeed);
                    break;
            }
        }
    }

    // ==================== HOLONOMIC CONTROL METHODS ====================

    /** Holonomic motion at a fixed angle with heading correction from navx. */
    private void execHolonomicNavx(double speed) {
        double currentAngle = navx.getRotationZ();
        double pidValue = holonomicNavxPid.calculatePID(targetAngle, currentAngle);
        titan.driveHolonomicPidRotation(speed, holonomicAngle, pidValue);
    }

    /** Holonomic motion holding a constant distance from a wall (lidar). */
    private void execHolonomicLidar(double speed) {
        double pidValue = 0;
        if (angle > -0) {
            double usedDistance = lidar.distance(angle);
            if (usedDistance < 0) return;

            pidValue = holonomicLidarPid.calculatePID(offset, usedDistance);

            // Convert the lidar angle into the math coordinate system.
            // Lidar: 90=east, 180=south, 270=west, 0/360=north.
            // Math:  0=east, 90=north, 180=west, 270=south.
            int lidarMathAngle = (90 - angle + 360) % 360;

            // Where the wall is relative to the movement direction.
            int relativeAngle = (lidarMathAngle - holonomicAngle + 360) % 360;

            // If the wall is on the right of the movement vector (relative angle 0-180),
            // correct left (negative); if it's on the left (180-360), correct right (positive).
            // The PID returns a positive value when we need to move away from the wall,
            // so invert the sign when the wall is on the right.
            if (relativeAngle <= 180) {
                pidValue = -pidValue;
            }
        }

        titan.driveHolonomicPidRotation(speed, holonomicAngle, pidValue);
    }

    private void execNavxDrive(double speed) {
        double currentAngle = navx.getRotationZ();
        double pidValue = navxPid.calculatePID(targetAngle, currentAngle);
        titan.drive(speed, pidValue, direction);
    }

    private void execLidar(double speed) {
        double usedDistance = lidar.distance(angle);
        if (usedDistance < 0) return;
        double error = offset - usedDistance;
        double pidValue = lidarPid.calculatePID(offset, usedDistance);
        String execLidarEncLog = String.format("\n currentDistance = %f \n targetDistance = %f\n error = %.2f\n pidvalue = %.2f", usedDistance, offset, error, pidValue);
        log(execLidarEncLog);
        if (angle > 180) {
            pidValue = -pidValue;
        }
        if (direction == MotorDirection.FORWARD) {
            pidValue = -pidValue;
        }
        titan.drive(speed, pidValue, direction);
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }

    @Override
    public void end(boolean interrupted) {
        String marker = "";
        String modeStr = mode.toString().toUpperCase();
        if (modeStr.contains("HOL")) {
            marker += "HOLONOMIC_";
        }
        if (modeStr.contains("NAVX")) {
            marker += "NAVX_";
        }
        if (modeStr.contains("LIDAR")) {
            marker += "LIDAR_";
        }
        if (modeStr.contains("DISTANCE")) {
            marker += "DISTANCE_";
        }
        if (modeStr.contains("ENC")) {
            marker += "ENC_";
        }
        if (modeStr.contains("SCURVE")) {
            marker += "SCURVE";
        }
        log("[" + this.getClass().getSimpleName() + " mode: " + marker + "] Command ended. Interrupted: " + interrupted);
    }

    /** After a navx-stabilized move, finely rotate to the target lidar angle and stop. */
    private void standProud() {
        if (!timer.hasElapsed(1)) {
            return;
        }
        // Current yaw, always in [-180, 180].
        double rotation = navx.getRotationZ();

        // Remaining angle to the target, accounting for the ±180 wraparound.
        double angleRemaining = getShortestAngleDifference(rotation, angle);

        // Target reached (dead band to prevent oscillation).
        if (Math.abs(angleRemaining) <= Constants.STRAIGHT_DRIVE_DEAD_BAND) {
            titan.stopDrive();
            isFinished = true;
            log(String.format("[STRAIGHT DRIVE STANDPROUD] Target reached! Final error: %.2f", angleRemaining));
            return;
        }

        double outputSpeed = Constants.MIN_TURN_SPEED;

        // Direction is decided every iteration: angleRemaining > 0 => target is to the left
        // (turn left), < 0 => target is to the right (turn right). This handles the ±180 wrap.
        MotorDirection currentDirection;
        if (angleRemaining > 0) {
            currentDirection = MotorDirection.TURNLEFT;
        } else {
            currentDirection = MotorDirection.TURNRIGHT;
        }
        System.out.println(currentDirection);
        titan.drive(outputSpeed, currentDirection);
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
}
