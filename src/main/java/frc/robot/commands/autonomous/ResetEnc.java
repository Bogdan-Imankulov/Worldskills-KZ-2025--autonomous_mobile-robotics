package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;
import edu.wpi.first.wpilibj.Timer;

import static frc.robot.RobotContainer.*;

public class ResetEnc extends CommandBase {

    private boolean isFinished = false;
    private final Timer timer = new Timer();
    private final double seconds;

    public ResetEnc() {
        /* add requirements */
        addRequirements(titan);
        this.seconds = 1;
    }
    public ResetEnc(double seconds) {
        /* add requirements */
        addRequirements(titan);
        this.seconds = seconds;
    }

    @Override
    public void execute() {
        isFinished = timer.hasElapsed(seconds);
    }

    @Override
    public void initialize() {
        titan.resetEnc();
        timer.start();
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
    @Override
    public void end(boolean interrupted) {
        titan.stopDrive();
        log(String.format("[%s] Command ended. Interrupted: %s", this.getClass().getSimpleName(), interrupted));
    }
}