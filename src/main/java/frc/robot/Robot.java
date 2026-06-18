/*----------------------------------------------------------------------------*/
/* Copyright (c) 2017-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.livewindow.LiveWindow;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.enums.DetectorType;
import org.opencv.core.Core;
import org.opencv.core.Scalar;

import static frc.robot.RobotContainer.*;

/**
 * Main robot class. The VM automatically runs this class and calls the mode
 * methods described in the {@link TimedRobot} documentation. Robot structure
 * lives in {@link RobotContainer}; this class only schedules commands and runs
 * the command scheduler.
 */
public class Robot extends TimedRobot {

    private Command autonomousCommand;
    private Command teleopCommand;
    private final RobotContainer robotContainer;

    public Robot() {
        super(0.08); // 80 ms main loop period
        NetworkTableInstance.getDefault().setUpdateRate(0.5);
        LiveWindow.setEnabled(false);
        LiveWindow.disableAllTelemetry();
        robotContainer = new RobotContainer();
    }

    @Override
    public void robotInit() {
        // Load OpenCV native library before any vision code runs.
        System.loadLibrary(Core.NATIVE_LIBRARY_NAME);

        // HSV color ranges for the on-RoboRIO color detectors.
        cvSubsystem.addColors(DetectorType.BLUE, new Scalar(90, 45, 150), new Scalar(110, 255, 255));
        cvSubsystem.addColors(DetectorType.GREEN, new Scalar(45, 45, 150), new Scalar(65, 255, 255));
        cvSubsystem.addColors(DetectorType.YELLOW, new Scalar(12, 60, 150), new Scalar(40, 255, 255));
        cvSubsystem.enableDetector(DetectorType.BLUE);
        cvSubsystem.enableDetector(DetectorType.GREEN);
        cvSubsystem.enableDetector(DetectorType.YELLOW);

        // Register sendable subsystems on the dashboard.
        SmartDashboard.putData("Titan", titan);
        SmartDashboard.putData("Servo", servo);
        SmartDashboard.putData("DigitalInput", digitalIO);
        SmartDashboard.putData("Controls", controls);
        SmartDashboard.putData("Lidar", lidar);
        SmartDashboard.putData("Sensors", sensors);
        SmartDashboard.putData("CCS", colorCamera);
        SmartDashboard.putData(CommandScheduler.getInstance());
    }

    /**
     * Called every robot packet, regardless of mode. Runs the command scheduler,
     * which polls buttons, runs scheduled commands, and calls subsystem periodics.
     */
    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            autonomousCommand.schedule();
        }
    }

    @Override
    public void autonomousPeriodic() {
    }

    @Override
    public void teleopInit() {
        teleopCommand = robotContainer.getTeleOpCommand();
        // Stop autonomous when teleop starts.
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
        if (teleopCommand != null) {
            teleopCommand.schedule();
        }
    }

    @Override
    public void teleopPeriodic() {
    }

    @Override
    public void testInit() {
        // Cancel all running commands at the start of test mode, then run teleop.
        CommandScheduler.getInstance().cancelAll();
        teleopCommand = robotContainer.getTeleOpCommand();
        if (teleopCommand != null) {
            teleopCommand.schedule();
        }
    }

    @Override
    public void testPeriodic() {
    }
}
