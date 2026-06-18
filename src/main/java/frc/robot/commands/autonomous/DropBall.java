package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.*;

/**
 * Competition-time code (WorldSkills 2025): written ad-hoc for the specific arena
 * task (ball sorting), not part of the active robot routine. Kept for reference only.
 *
 * <p>Runs the arm servo for a fixed time to drop a ball.
 */
public class DropBall extends CommandBase {

    private final int dropSpeed;
    private boolean isFinished = false;
    private final Timer timer = new Timer();
    private final double seconds = 1;

    public DropBall(int dropSpeed) {
        this.dropSpeed = dropSpeed;
    }

    @Override
    public void initialize() {
        servo.turnArmServo(dropSpeed);
        timer.start();
    }

    @Override
    public void execute() {
        isFinished = timer.hasElapsed(seconds);
        if (isFinished) {
            servo.stopArmServo();
        }
    }

    @Override
    public void end(boolean interrupted) {
        servo.stopArmServo();
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}