package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.Constants;
import frc.robot.enums.ServoType;
import frc.robot.gamepad.OI;

import static frc.robot.RobotContainer.*;

/**
 * Teleop command. Holonomic driving from the left stick, with D-pad/bumper fine
 * control and claw/lift cycling on the face buttons.
 */
public class DrivePad extends CommandBase {

    private boolean isStart = true;

    // Stick dead zone: ignore small values to avoid drift.
    private static final double STICK_DEADZONE = 0.3;

    public DrivePad() {
    }

    @Override
    public void initialize() {
        servo.turnServo(ServoType.LIFT, Constants.LIFT_TO_SHELF);
        servo.turnServo(ServoType.CLAW, Constants.CLAW_OPENED);
    }

    @Override
    public void execute() {
        if (digitalIO.isStartButtonPressed()) {
            isStart = true;
        }

        if (!isStart) {
            return;
        }

        xboxOi.setControllerState();

        // Left stick coordinates. Y is inverted on the controller (-1 = up).
        double stickX = -xboxOi.getLStickY();
        double stickY = xboxOi.getLStickX();

        // Magnitude = distance from the stick center.
        double magnitude = Math.sqrt(stickX * stickX + stickY * stickY);

        if (magnitude > STICK_DEADZONE) {
            // Drive holonomically toward the stick direction.
            if (magnitude > 1.0) {
                magnitude = 1.0;
            }
            double targetAngle = getTargetAngle(stickY, stickX);
            double speed = Math.min(magnitude * 100.0, 75);
            log("targetAngle = " + targetAngle);
            titan.driveHolonomicPidRotation(speed, targetAngle, 0);
            return;
        }

        // Stick in dead zone: handle the buttons instead.
        if (xboxOi.getLBumper()) {
            // Fine positioning via D-pad at minimum speed.
            if (xboxOi.getDpadDirection() == OI.DPadDirection.UP) {
                titan.backward(Constants.MIN_SPEED);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.DOWN) {
                titan.forward(Constants.MIN_SPEED);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.LEFT) {
                titan.left(Constants.MIN_SPEED);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.RIGHT) {
                titan.right(Constants.MIN_SPEED);
            } else {
                titan.stopAll();
                titan.stopLift();
            }
        } else if (xboxOi.getRBumper()) {
            // Right bumper: lift control and turning.
            if (xboxOi.getDpadDirection() == OI.DPadDirection.UP) {
                log("liftup");
                titan.lift(-35);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.DOWN) {
                log("liftdown");
                titan.lift(35);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.LEFT) {
                titan.turnLeft(Constants.MIN_SPEED);
            } else if (xboxOi.getDpadDirection() == OI.DPadDirection.RIGHT) {
                titan.turnRight(Constants.MIN_SPEED);
            } else {
                titan.stopDrive();
                titan.stopLift();
            }
        } else if (xboxOi.getBButton()) {
            servo.clawCycle();
            Timer.delay(0.6);
            log("[DrivePad] Button pressed: B - Claw cycle");
        } else if (xboxOi.getAButton()) {
            servo.liftCycle();
            Timer.delay(0.6);
            log("[DrivePad] Button pressed: A - Lift cycle");
        } else if (xboxOi.getXButton()) {
            titan.resetEnc();
            Timer.delay(0.6);
            log("[DrivePad] Button pressed: X - Reset encoders");
        } else if (xboxOi.getYButton()) {
            log("[DrivePad] Button pressed: Y");
        } else {
            // Nothing pressed: stop everything.
            titan.stopDrive();
            titan.stopLift();
        }
    }

    /**
     * Converts stick coordinates into a target angle in the Lidar angle system
     * (0 = down, 90 = left, 180 = up, 270 = right), normalized to 0-360.
     */
    private static double getTargetAngle(double stickY, double stickX) {
        double angleDegrees = Math.toDegrees(Math.atan2(stickY, stickX));
        double targetAngle = 90.0 - angleDegrees;
        if (targetAngle < 0) {
            targetAngle += 360.0;
        }
        return targetAngle;
    }
}
