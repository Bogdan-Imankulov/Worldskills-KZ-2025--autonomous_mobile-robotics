package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.*;


public class TimerCommand extends CommandBase {

	private double seconds;

	private boolean isFinished;
    private final Timer timer = new Timer();

	public TimerCommand(double seconds) {
		this.seconds = seconds;
	}

	@Override
	public void execute() {
		isFinished = timer.hasElapsed(seconds);
	}

    @Override
    public void initialize() {
        timer.start();
    }

    @Override
	public boolean isFinished() {
		return isFinished;
	}
    @Override
    public void end(boolean interrupted) {
        log(String.format("[%s] Command ended [ DELAY: %.2f ]. Interrupted: %s", this.getClass().getSimpleName(), seconds, interrupted));
    }
}
