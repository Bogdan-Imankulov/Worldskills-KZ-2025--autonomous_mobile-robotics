package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.*;

public class WaitTillButton extends CommandBase {

	private boolean isFinished = false;

    public WaitTillButton() {
        addRequirements(digitalIO);
    }

    @Override
	public void execute() {
        isFinished = digitalIO.isStartButtonPressed();
	}

	@Override
	public boolean isFinished() {
		return isFinished;
	}
    @Override
    public void end(boolean interrupted) {
        log(String.format("[%s] Command ended. Interrupted: %s", this.getClass().getSimpleName(), interrupted));
    }
}
