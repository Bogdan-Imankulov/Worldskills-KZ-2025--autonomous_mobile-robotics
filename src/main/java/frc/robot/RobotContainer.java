/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.DrivePad;
import frc.robot.commands.Labyrinth;
import frc.robot.commands.autonomous.LogCommand;
import frc.robot.commands.autonomous.StopDrive;
import frc.robot.commands.autonomous.TimerCommand;
import frc.robot.gamepad.OI;
import frc.robot.subsystems.*;
import frc.robot.utils.Logger;

/**
 * Central wiring point of the robot. Holds the single shared instances of every
 * subsystem and the top-level teleop / autonomous commands, plus a few small
 * static helpers that the rest of the code imports statically.
 *
 * <p>Subsystems are exposed as {@code public static} fields so that commands can
 * reference them via {@code import static frc.robot.RobotContainer.*}.
 */
public class RobotContainer {

    // Subsystems (shared instances)
    public final static OI xboxOi = new OI();
    public final static TitanQuadSubsystem titan = new TitanQuadSubsystem();
    public final static NavXSubsystem navx = new NavXSubsystem();
    public final static SensorsSubsystem sensors = new SensorsSubsystem();
    public final static LidarSubsystem lidar = new LidarSubsystem();
    public final static ColorCameraSubsystem colorCamera = new ColorCameraSubsystem();
    public final static OpenCvSubsystem cvSubsystem = new OpenCvSubsystem();
    public final static ServoSubsystem servo = new ServoSubsystem();
    public final static DigitalInputOutputSubsystem digitalIO = new DigitalInputOutputSubsystem();
    public final static ControlsSubsystem controls = new ControlsSubsystem();

    /** Default pause inserted between autonomous steps, in seconds. */
    public final static double DEFAULT_COMMAND_DELAY_SECONDS = 0.1;

    // Top-level commands
    private final Command teleop = new DrivePad();
    private final Command auto = new Labyrinth();

    public RobotContainer() {}

    /** Rounds a value to 2 decimal places for dashboard display. */
    public static double round2(double v) {
        return Math.round(v * 100.0) / 100.0;
    }

    /**
     * Builds a "sleep" step: stops the drive (and optionally the lift), waits, then logs.
     *
     * @param shouldStopLift whether the lift motor should be stopped as well
     */
    public static SequentialCommandGroup sleepCommand(boolean shouldStopLift) {
        return sleepCommand(shouldStopLift, DEFAULT_COMMAND_DELAY_SECONDS);
    }

    public static SequentialCommandGroup sleepCommand(boolean shouldStopLift, double seconds) {
        return new SequentialCommandGroup(
                new StopDrive(shouldStopLift),
                new TimerCommand(seconds),
                new LogCommand("SLEEP_COMMAND", String.format("LIFT: %s SEC: %s", shouldStopLift, seconds)));
    }

    public static SequentialCommandGroup sleepCommand(double seconds) {
        return sleepCommand(false, seconds);
    }

    public static SequentialCommandGroup sleepCommand() {
        return sleepCommand(false, DEFAULT_COMMAND_DELAY_SECONDS);
    }

    public static void log(String message) {
        Logger.log(message);
    }

    public static void longDelayedLog(String message) {
        Logger.longDelayedLog(message);
    }

    public static void immediateLog(String message) {
        Logger.immediateLog(message);
    }

    /** @return the command to run in autonomous. */
    public Command getAutonomousCommand() {
        return auto;
    }

    /** @return the command to run in teleop. */
    public Command getTeleOpCommand() {
        return teleop;
    }
}
