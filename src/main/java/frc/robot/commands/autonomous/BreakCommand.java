package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;

/**
 * Competition-time code (WorldSkills 2025): written ad-hoc for the specific arena
 * task, not part of the active robot routine. Kept for reference only.
 *
 * <p>Finishes immediately on the first {@code execute()}; used as a sequence breakpoint.
 */
public class BreakCommand extends CommandBase {

    private boolean isFinished = false;

    public BreakCommand() {
    }

    @Override
    public void initialize() {
    }

    @Override
    public void execute() {
        isFinished = true;
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}