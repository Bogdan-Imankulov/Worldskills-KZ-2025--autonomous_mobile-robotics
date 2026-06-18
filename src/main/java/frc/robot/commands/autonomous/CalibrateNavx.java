package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.CommandBase;

import static frc.robot.RobotContainer.log;
import static frc.robot.RobotContainer.navx;

public class CalibrateNavx extends CommandBase {
    private boolean isFinished = false;

    public CalibrateNavx() {
        addRequirements(navx);
    }

    @Override
    public void initialize() {
        navx.calibrate();
    }

    @Override
    public void end(boolean interrupted) {
        log(String.format("[%s] Command ended. Interrupted: %s", this.getClass().getSimpleName(), interrupted));
    }

    @Override
    public void execute() {
        isFinished = !navx.isCalibrating();
    }

    @Override
    public boolean isFinished() {
        return isFinished;
    }
}
