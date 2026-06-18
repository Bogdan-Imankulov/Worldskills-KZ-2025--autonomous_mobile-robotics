package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.enums.ServoType;

import static frc.robot.Constants.*;
import static frc.robot.RobotContainer.log;
import static frc.robot.RobotContainer.servo;

public class ServoMovement extends CommandBase {


    private final int servoAngle;
    private final Timer timer = new Timer();

    private final ServoType mode;

    private ServoMovement(ServoType mode, int servoAngle) {
        this.mode = mode;
        this.servoAngle = servoAngle;
    }

    public static ServoMovement openClaw() {
        return new ServoMovement(ServoType.CLAW, CLAW_OPENED);
    }

    public static ServoMovement closeClaw() {
        return new ServoMovement(ServoType.CLAW, CLAW_CLOSED);
    }

    public static ServoMovement halfOpenClaw() {
        return new ServoMovement(ServoType.CLAW, CLAW_HALF_OPENED);
    }
    public static ServoMovement halfCloseClaw() {
        return new ServoMovement(ServoType.CLAW, CLAW_HALF_CLOSED);
    }

    public static ServoMovement liftToSelf() {
        return new ServoMovement(ServoType.LIFT, LIFT_TO_SELF);
    }

    public static ServoMovement liftToGround() {
        return new ServoMovement(ServoType.LIFT, LIFT_TO_GROUND);
    }

    public static ServoMovement liftToShelf() {
        return new ServoMovement(ServoType.LIFT, LIFT_TO_SHELF);
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(1.2);
    }

    @Override
    public void initialize() {
        timer.start();
        switch (mode) {
            case CLAW:
                servo.turnServo(ServoType.CLAW, servoAngle);
                break;
            case LIFT:
                servo.turnServo(ServoType.LIFT, servoAngle);
                break;
            default:
                break;
        }
    }

    @Override
    public void end(boolean interrupted) {
        String marker = mode.toString().toUpperCase() + " ";
        switch (mode) {
            case LIFT:
                switch (servoAngle) {
                    case 0:
                        marker+= "TO THE SELF";
                        break;
                    case 90:
                        marker+= "TO THE GROUND";
                        break;
                    case 180:
                        marker+= "TO SHELF";
                        break;
                    default:
                        break;
                }
            case CLAW:
                switch (servoAngle) {
                    case 0:
                        marker+= "OPENED";
                        break;
                    case 100:
                        marker+= "HALFOPENED";
                        break;
                    case 140:
                        marker+= "CLOSED";
                        break;
                    default:
                        break;
                }
        }
        log("[" + this.getClass().getSimpleName() + " mode: " + marker + "] Command ended. Interrupted: " + interrupted);
    }

    @Override
    public void execute() {

    }
}
