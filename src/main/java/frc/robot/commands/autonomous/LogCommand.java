package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.utils.Logger;

import static frc.robot.RobotContainer.*;

public class LogCommand extends CommandBase {

    private final boolean stop;
    private String message;
	private String msgKey;

	private boolean isFinished = false;

	public LogCommand(String msgKey, String message) {
		this.msgKey = msgKey;
		this.message = message;
        stop = false;
        addRequirements();
	}
    public LogCommand(String msgKey, String message, boolean stop) {
        this.msgKey = msgKey;
        this.message = message;
        this.stop = stop;
        addRequirements(titan);
    }

	@Override
	public void execute() {
		immediateLog("[Log] " + msgKey + ": " + message);
		isFinished = true;
	}


	@Override
	public boolean isFinished() {
		return isFinished;
	}
    @Override
    public void end(boolean interrupted) {
        if (stop) {
            titan.stopDrive();
        }
    }
}
