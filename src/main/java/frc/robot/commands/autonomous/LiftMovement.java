package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.Constants;
import frc.robot.enums.LiftMode;
import frc.robot.enums.ServoType;

import static frc.robot.RobotContainer.*;

public class LiftMovement extends CommandBase {

    private final LiftMode mode;
    private final int speed;
    private final int turnAngle;
    private final Timer timer = new Timer();
    private final double seconds;
    private boolean isFinished = false;
    private boolean stopped = false;

    private LiftMovement(LiftMode mode, int speed, int turnAngle) {
        this.mode = mode;
        this.speed = speed;
        this.turnAngle = turnAngle;
        this.seconds = 0.0;
    }

    // By time (seconds).
    private LiftMovement(LiftMode mode, int speed, double seconds) {
        this.mode = mode;
        this.speed = speed;
        this.seconds = seconds;
        this.turnAngle = -1;
    }

    public static LiftMovement upToSwitch() {
        return new LiftMovement(LiftMode.UP_TO_SWITCH, -40, -1);
    }

    public static LiftMovement upBySec(double sec) {
        return new LiftMovement(LiftMode.UP_BY_SEC, -40, sec);
    }


    public static LiftMovement downToSwitch() {
        return new LiftMovement(LiftMode.DOWN_TO_SWITCH, 40, -1);
    }

    public static LiftMovement downBySec(double sec) {
        return new LiftMovement(LiftMode.DOWN_BY_SEC, 40, sec);
    }


    public static LiftMovement forwardToSwitch() {
        return new LiftMovement(LiftMode.FORWARD_TO_SWITCH, 15, -1);
    }

    public static LiftMovement backwardToSwitch() {
        return new LiftMovement(LiftMode.BACKWARD_TO_SWITCH, -15, -1);
    }

    public static LiftMovement forwardBySec(double sec) {
        return new LiftMovement(LiftMode.FORWARD_BY_SEC, 15, sec);
    }

    public static LiftMovement backwardBySec(double sec) {
        return new LiftMovement(LiftMode.BACKWARD_BY_SEC, -15, sec);
    }


    public static LiftMovement turn(int turnAngle) {
        return new LiftMovement(LiftMode.TURN, -1, turnAngle);
    }

    public static LiftMovement turnToFirstStorage(){
        return turn(Constants.FIRST_STORAGE);
    }
    public static LiftMovement turnToSecondStorage(){
        return turn(Constants.SECOND_STORAGE);
    }


    @Override
    public void end(boolean interrupted) {
        switch (mode) {
            case FORWARD_TO_SWITCH:
            case BACKWARD_TO_SWITCH:
            case FORWARD_BY_SEC:
            case BACKWARD_BY_SEC:
                servo.extendServo(0);
                break;
            case UP_TO_SWITCH:
            case DOWN_TO_SWITCH:
            case UP_BY_SEC:
            case DOWN_BY_SEC:
                titan.lift(0);
                break;
        }
        log("[" + this.getClass().getSimpleName() + " mode: " + mode + "] Command ended. Interrupted: " + interrupted);
    }

    @Override
    public void execute() {
        if (this.mode == LiftMode.TURN) {
            isFinished = false;
        }
        switch (mode) {
            case TURN:
                isFinished = servo.getPosition(ServoType.TURN) == turnAngle;
                break;
            case UP_TO_SWITCH:
            case DOWN_TO_SWITCH:
                if (!stopped) {
                    double liftResult = titan.lift(speed);
                    isFinished = liftResult == 0;
                    break;
                }
                break;
            case UP_BY_SEC:
            case DOWN_BY_SEC:
                titan.lift(speed);
            case FORWARD_TO_SWITCH:
            case BACKWARD_TO_SWITCH:
                if (!stopped) {
                    isFinished = servo.extendServo(speed) == 0;
                    break;
                }
                break;
            case FORWARD_BY_SEC:
            case BACKWARD_BY_SEC:
                servo.extendServo(speed);
        }
        if (isFinished && !stopped) {
            stopped = true;
            String modeStr = mode.toString().toUpperCase();
            if (modeStr.contains("FORWARD") || modeStr.contains("BACKWARD")) {
                servo.extendServo(0);
                timer.start();
//                servo.extendServo(-(speed * 2));
            }
            if (modeStr.contains("UP") || modeStr.contains("DOWN")) {
                titan.lift(0);
                timer.start();
            }
        }
    }

    @Override
    public void initialize() {
        switch (mode) {
            case TURN:
                timer.start();
                servo.turnServo(ServoType.TURN, turnAngle);
                break;
            case UP_BY_SEC:
            case FORWARD_BY_SEC:
            case DOWN_BY_SEC:
            case BACKWARD_BY_SEC:
                stopped = true;
                timer.start();
                break;
            default:
                break;
        }
    }

    @Override
    public boolean isFinished() {
        if (this.mode == LiftMode.TURN) {
            return timer.hasElapsed(1.2);
        }
        return timer.hasElapsed(seconds);
    }
}
