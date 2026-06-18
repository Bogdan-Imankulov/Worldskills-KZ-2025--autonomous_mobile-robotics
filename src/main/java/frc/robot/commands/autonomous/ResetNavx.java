package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.log;
import static frc.robot.RobotContainer.navx;

public class ResetNavx extends CommandBase {

    private boolean isFinished = false;
    private final Timer timer = new Timer();

    public ResetNavx() {
        addRequirements(navx);
    }

    @Override
    public void initialize() {
        timer.start();
        navx.resetRotationZ();
        log(String.format("[%s] Reset navx", this.getClass().getSimpleName()));
    }

    @Override
    public void execute() {
        if (timer.hasElapsed(2)){
            isFinished=true;
        }
    }

    @Override
    public void end(boolean interrupted) {
        timer.stop();
        log(String.format("[%s] Command ended. Interrupted: %s", this.getClass().getSimpleName(), interrupted));
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}
