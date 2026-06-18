package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.titan;

/**
 * Competition-time code (WorldSkills 2025): written ad-hoc for the specific arena
 * task, not part of the active robot routine. Kept for reference only.
 *
 * <p>Shakes the robot (turn left/right, then forward/back) to settle a held object.
 */
public class ShakeCommand extends CommandBase {

    private final Timer timer = new Timer();
    private final boolean isFinished = false;

    public ShakeCommand() {
    }

    @Override
    public void initialize() {
        timer.start();
    }

    @Override
    public void execute() {

        titan.turnLeft(80);
        Timer.delay(0.2);
        titan.turnRight(80);
        Timer.delay(0.2);
        titan.stopDrive();
        timer.reset();
        titan.forward(80);
        Timer.delay(0.2);
        titan.backward(80);
        Timer.delay(0.2);
        titan.stopDrive();
        timer.reset();
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}