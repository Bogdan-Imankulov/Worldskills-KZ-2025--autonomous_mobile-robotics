package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.*;

public class StopDrive extends CommandBase {

	private boolean isFinished = false;
    private boolean shouldStopLift = false;

	public StopDrive(boolean shouldStopLift) {
		/* add requirements */
        this.shouldStopLift = shouldStopLift;
        addRequirements(titan);
	}

    public static StopDrive stopDrive() {
        return new StopDrive(false);
    }

    public static StopDrive stopDriveAndLift(){
        return new StopDrive(true);
    }

	@Override
	public void execute() {
		titan.stopDrive();
        if (shouldStopLift){
            titan.stopLift();
        }
		isFinished = true;
	}

	@Override
	public boolean isFinished() {
		return isFinished;
	}

    @Override
    public void end(boolean interrupted) {
//        log(String.format("[%s] Command ended. Interrupted: %s", this.getClass().getSimpleName(), interrupted));
    }
}
