package frc.robot.subsystems;

import com.studica.frc.TitanQuad;
import com.studica.frc.TitanQuadEncoder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.enums.MotorDirection;

import static frc.robot.Constants.*;
import static frc.robot.Constants.threeWheels;
import static frc.robot.RobotContainer.*;

/**
 * Drive base and lift, driven by a Studica TitanQuad motor controller.
 *
 * <p>The base is a three-wheel omni drive with wheels placed at the vertices of
 * a triangle (left, right, back); motor 3 drives the lift. Besides the simple
 * tank-style helpers (forward/turn/strafe) it provides holonomic motion via
 * {@link #driveHolonomicPidRotation(double, double, double)}.
 */
public class TitanQuadSubsystem extends SubsystemBase {

    // Drive + lift motors.
    private final TitanQuad leftMotor;
    private final TitanQuad rightMotor;
    private final TitanQuad backMotor;
    private final TitanQuad liftMotor;
    private final TitanQuadEncoder leftEncoder;
    private final TitanQuadEncoder rightEncoder;
    private final TitanQuadEncoder backEncoder;
    private final TitanQuadEncoder liftEncoder;
    private final double encSpeedScale = 1 / 1.95;

    // Wheel axis angles (math coordinate system, radians) for holonomic kinematics.
    private final double apexOfTriangleAngle = 113;
    private final double backWheelAngle = lidarAngleToMathRadians(270);
    private final double leftWheelAngle = lidarAngleToMathRadians(90 + apexOfTriangleAngle / 2);
    private final double rightWheelAngle = lidarAngleToMathRadians(90 - apexOfTriangleAngle / 2);

    public TitanQuadSubsystem() {
        leftMotor = new TitanQuad(Constants.TITAN_ID, LEFT_MOTOR);
        rightMotor = new TitanQuad(Constants.TITAN_ID, RIGHT_MOTOR);
        backMotor = new TitanQuad(Constants.TITAN_ID, Constants.BACK_MOTOR);
        liftMotor = new TitanQuad(Constants.TITAN_ID, Constants.LIFT_MOTOR);

        leftEncoder = new TitanQuadEncoder(leftMotor, LEFT_MOTOR, Constants.DISTANCE_PER_TICK);
        rightEncoder = new TitanQuadEncoder(rightMotor, RIGHT_MOTOR, Constants.DISTANCE_PER_TICK);
        backEncoder = new TitanQuadEncoder(backMotor, Constants.BACK_MOTOR, Constants.DISTANCE_PER_TICK);
        liftEncoder = new TitanQuadEncoder(liftMotor, Constants.LIFT_MOTOR, Constants.DISTANCE_PER_TICK);
    }

    /**
     * Sets the speed of a single motor.
     *
     * @param motorIndex   0 - left, 1 - right, 2 - back, 3 - lift
     * @param speedPercent range -100..100 (0 = stop)
     */
    public void setMotorSpeed(int motorIndex, double speedPercent) {
        double speed = speedPercent / 100;
        switch (motorIndex) {
            case 0:
                leftMotor.set(speed);
                break;
            case 1:
                rightMotor.set(speed);
                break;
            case 2:
                backMotor.set(speed);
                break;
            case 3:
                liftMotor.set(speed);
                break;
            default:
                DriverStation.reportError("Wrong motor index", false);
        }
    }

    public void drive(double speed, MotorDirection direction) {
        switch (direction) {
            case FORWARD:
                this.forward((int) speed);
                break;
            case BACKWARD:
                this.backward((int) speed);
                break;
            case LEFT:
                this.left((int) speed);
                break;
            case RIGHT:
                this.right((int) speed);
                break;
            case TURNLEFT:
                this.turnLeft((int) speed);
                break;
            case TURNRIGHT:
                this.turnRight((int) speed);
                break;
            case SOLO_MOTOR_LEFT:
                this.soloMotorLeft((int) speed);
                break;
            case SOLO_MOTOR_RIGHT:
                this.soloMotorRight((int) speed);
                break;
            default:
                System.err.println("wrong motor direction");
                break;
        }
    }

    private void soloMotorRight(int speed) {
        setMotorSpeed(RIGHT_MOTOR, speed);
    }

    private void soloMotorLeft(int speed) {
        setMotorSpeed(LEFT_MOTOR, speed);
    }

    public void forward(int speed) {
        setMotorSpeed(LEFT_MOTOR, speed);
        setMotorSpeed(RIGHT_MOTOR, threeWheels ? -speed : speed);
    }

    public void backward(int speed) {
        forward(-speed);
    }

    public void left(int speed) {
        if (threeWheels) {
            setMotorSpeed(LEFT_MOTOR, Math.round(speed * -0.55));
            setMotorSpeed(RIGHT_MOTOR, Math.round(speed * -0.55));
            setMotorSpeed(BACK_MOTOR, speed);
        } else {
            setMotorSpeed(LEFT_MOTOR, -speed);
            setMotorSpeed(RIGHT_MOTOR, speed);
        }
    }

    public void right(int speed) {
        left(-speed);
    }

    public void turnLeft(int speed) {
        if (threeWheels) {
            setMotorSpeed(LEFT_MOTOR, -speed);
            setMotorSpeed(RIGHT_MOTOR, -speed);
            setMotorSpeed(BACK_MOTOR, -speed);
        } else {
            left(speed);
        }
    }

    public void turnRight(int speed) {
        turnLeft(-speed);
    }

    public void drive(double speed, double pid, MotorDirection direction) {
        switch (direction) {
            case FORWARD:
                this.forward(speed, pid);
                break;
            case BACKWARD:
                this.backward(speed, pid);
                break;
            case LEFT:
                this.left((int) speed);
                break;
            case RIGHT:
                this.right((int) speed);
                break;
            case TURNLEFT:
                this.turnLeft((int) speed);
                break;
            case TURNRIGHT:
                this.turnRight((int) speed);
                break;
            case SOLO_MOTOR_LEFT:
                this.soloMotorLeft((int) speed);
                break;
            case SOLO_MOTOR_RIGHT:
                this.soloMotorRight((int) speed);
                break;
            default:
                System.err.println("wrong motor direction");
                break;
        }
    }

    // Forward/backward with a PID correction term applied differentially to the two front wheels.
    private void forward(double speed, double pid) {
        double leftOutput = speed - pid;
        double rightOutput = speed + pid;
        setMotorSpeed(0, (int) Math.round(leftOutput));
        setMotorSpeed(1, (int) Math.round(rightOutput));
    }

    private void backward(double speed, double pid) {
        forward(-speed, pid);
    }

    public double lift(double speed) {
        if (getLiftLowSwitch() && speed > 0) {
            speed = 0;
        }
        if (getLiftHighSwitch() && speed < 0) {
            speed = 0;
        }
        setMotorSpeed(LIFT_MOTOR, speed);
        return speed;
    }

    public void stopDrive() {
        setMotorSpeed(LEFT_MOTOR, 0);
        setMotorSpeed(RIGHT_MOTOR, 0);
        if (threeWheels) {
            setMotorSpeed(BACK_MOTOR, 0);
        }
    }

    public void stopLift() {
        setMotorSpeed(LIFT_MOTOR, 0);
    }

    public void stopAll() {
        stopDrive();
        stopLift();
    }

    /** @return encoder position of a motor in full output-shaft rotations. */
    public double getEnc(int motorIndex) {
        double encValue;
        switch (motorIndex) {
            case 0:
                encValue = leftEncoder.getEncoderDistance();
                break;
            case 1:
                encValue = rightEncoder.getEncoderDistance();
                break;
            case 2:
                encValue = backEncoder.getEncoderDistance();
                break;
            case 3:
            default:
                encValue = liftEncoder.getEncoderDistance();
        }
        return encValue / Constants.DISTANCE_PER_ROTATION;
    }

    public double getSpeed(int motorIndex) {
        double speed;
        switch (motorIndex) {
            case 0:
                speed = leftEncoder.getSpeed();
                break;
            case 1:
                speed = rightEncoder.getSpeed();
                break;
            case 2:
                speed = backEncoder.getSpeed();
                break;
            case 3:
            default:
                speed = liftEncoder.getSpeed();
        }
        return speed * encSpeedScale;
    }

    public void resetEnc() {
        leftEncoder.reset();
        rightEncoder.reset();
        backEncoder.reset();
        liftEncoder.reset();
    }

    /** Combined encoder distance for a given motion, used as an end condition for drive commands. */
    public double calculateCommonEnc(MotorDirection direction) {
        double leftEnc = this.getEnc(LEFT_MOTOR);
        double rightEnc = this.getEnc(RIGHT_MOTOR);
        double backEnc = this.getEnc(BACK_MOTOR);
        double commonEnc;
        switch (direction) {
            case FORWARD:
            case BACKWARD:
                commonEnc = ((Math.abs(leftEnc) + Math.abs(rightEnc)) / 2);
                break;
            case SOLO_MOTOR_LEFT:
                commonEnc = leftEnc;
                break;
            case SOLO_MOTOR_RIGHT:
                commonEnc = rightEnc;
                break;
            case TURNLEFT:
            case TURNRIGHT:
            case LEFT:
            case RIGHT:
                if (threeWheels) {
                    commonEnc = (Math.abs(backEnc));
                } else {
                    commonEnc = ((Math.abs(leftEnc) + Math.abs(rightEnc)) / 2);
                }
                break;
            case ALL_WHEELS:
            default:
                commonEnc = (Math.abs(leftEnc) + Math.abs(rightEnc) + Math.abs(backEnc)) / 3;
                break;
        }
        return commonEnc;
    }

    private boolean getSwitch(int motorIndex, boolean isHighSwitch) {
        double result;
        switch (motorIndex) {
            case 0:
                result = leftMotor.getLimitSwitch(0, !isHighSwitch);
                break;
            case 1:
                result = leftMotor.getLimitSwitch(1, !isHighSwitch);
                break;
            case 2:
                result = leftMotor.getLimitSwitch(2, !isHighSwitch);
                break;
            case 3:
                result = leftMotor.getLimitSwitch(3, isHighSwitch);
                break;
            default:
                return false;
        }
        return result > 0;
    }

    // Limit switches were disabled on the competition robot; kept as hooks.
    public boolean getLiftLowSwitch() {
        return false;
    }

    public boolean getLiftHighSwitch() {
        return false;
    }

    public boolean getExtendLowSwitch() {
        return true;
    }

    public boolean getExtendHighSwitch() {
        return true;
    }

    @Override
    public void periodic() {
        String msg = String.format("LiftLOW = %s, LiftHIGH = %s%nExtendLOW = %s, ExtendHIGH = %s%n",
                getLiftLowSwitch(), getLiftHighSwitch(), getExtendLowSwitch(), getExtendHighSwitch());
        longDelayedLog(msg);
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addDoubleProperty("Left speed", () -> round2(getSpeed(LEFT_MOTOR)), null);
        builder.addDoubleProperty("Right speed", () -> round2(getSpeed(RIGHT_MOTOR)), null);
        builder.addDoubleProperty("Back speed", () -> round2(getSpeed(Constants.BACK_MOTOR)), null);
        builder.addDoubleProperty("Lift speed", () -> round2(getSpeed(Constants.LIFT_MOTOR)), null);

        builder.addDoubleProperty("Left enc", () -> round2(getEnc(LEFT_MOTOR)), null);
        builder.addDoubleProperty("Right enc", () -> round2(getEnc(RIGHT_MOTOR)), null);
        builder.addDoubleProperty("Back enc", () -> round2(getEnc(Constants.BACK_MOTOR)), null);
        builder.addDoubleProperty("Lift enc", () -> round2(getEnc(Constants.LIFT_MOTOR)), null);

        builder.addBooleanProperty("Lift LOW", this::getLiftLowSwitch, null);
        builder.addBooleanProperty("Lift HIGH", this::getLiftHighSwitch, null);
        builder.addBooleanProperty("Extend LOW", this::getExtendLowSwitch, null);
        builder.addBooleanProperty("Extend HIGH", this::getExtendHighSwitch, null);
    }

    /**
     * Drives the three-wheel omni base holonomically (wheels at triangle vertices).
     *
     * @param speed           base speed (0-100)
     * @param directionAngle  movement direction in the Lidar angle system
     *                        (0 = south/down, 90 = west/left, 180 = north/up, 270 = east/right)
     * @param angleCorrection rotation correction term from the PID controller
     */
    public void driveHolonomicPidRotation(double speed, double directionAngle, double angleCorrection) {
        double angleRad = lidarAngleToMathRadians(directionAngle);

        // Project the movement vector onto each wheel axis: wheelSpeed = speed * sin(dir - wheelAngle).
        double backSpeed = speed * Math.sin(angleRad - backWheelAngle);
        double leftSpeed = speed * Math.sin(angleRad - leftWheelAngle);
        double rightSpeed = speed * Math.sin(angleRad - rightWheelAngle);

        // Normalize: if any wheel exceeds the maximum, scale all proportionally.
        double maxSpeed = Math.max(Math.abs(backSpeed), Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed)));
        if (maxSpeed > 100) {
            double scale = 100.0 / maxSpeed;
            backSpeed *= scale;
            leftSpeed *= scale;
            rightSpeed *= scale;
        }
        backSpeed += angleCorrection;
        leftSpeed += angleCorrection;
        rightSpeed += angleCorrection;

        // Wheel-to-output mapping (L0 R1 B2). The swap of left/right outputs is intentional.
        setMotorSpeed(RIGHT_MOTOR, -(int) Math.round(leftSpeed));
        setMotorSpeed(LEFT_MOTOR, -(int) Math.round(rightSpeed));
        setMotorSpeed(BACK_MOTOR, -(int) Math.round(backSpeed));
    }

    /**
     * Converts a direction angle from the Lidar angle system to math-coordinate radians.
     *
     * @param directionAngle angle in the Lidar system, degrees
     * @return angle in the math coordinate system, radians
     */
    public static double lidarAngleToMathRadians(double directionAngle) {
        double mathAngle = (directionAngle - 270) % 360;
        return Math.toRadians(mathAngle);
    }
}
