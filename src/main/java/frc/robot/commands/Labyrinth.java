package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.autonomous.*;
import frc.robot.enums.MotorDirection;

import static frc.robot.RobotContainer.sleepCommand;

/**
 * The autonomous routine for the labyrinth task. The active sequence is built in
 * the constructor; the {@code fromXToY} factory methods below are reusable
 * zone-to-zone segments.
 */
public class Labyrinth extends SequentialCommandGroup {

    public Labyrinth() {
        addCommands(
                new WaitTillButton(),
                ServoMovement.openClaw(),
                StraightDrive.holonomicLidarDistance(70, 90, 90, 180, 700, true),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(60, 0, 180, 270, 1500, true),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(70, 90, -99, 180, 850, true),
                sleepCommand(),
                ServoMovement.closeClaw());
    }

    // ----------------------------------------------------------------------------------
    // Competition-time code (WorldSkills 2025). The zone-to-zone segments below were
    // tuned ad-hoc for the specific arena layout and are not used by the active routine
    // above (they are referenced only by SortBallsCommand). Kept for reference.
    // ----------------------------------------------------------------------------------

    public static Command fromStartZoneToInit() {
        return new SequentialCommandGroup(
                StraightDrive.holonomicLidarDistance(50, 0, 180, 270, 400, true),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 90, 270, 180, 600, true),
                sleepCommand());
    }

    public static Command fromInitToFirstZone() {
        return new SequentialCommandGroup(
                StraightDrive.holonomicLidarDistance(50, 90, 270, 180, 2000, true),
                sleepCommand(),
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 270, 90, 180, 250, false),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 0, 180, 90, 350, false),
                sleepCommand(),
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand(3));
    }

    public static Command fromFirstZoneToInit() {
        return new SequentialCommandGroup(
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 90, 90, 180, 2000, true),
                sleepCommand(),
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 270, 270, 180, 250, false),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 0, 180, 270, 600, true),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 180, 180, 270, 350, false),
                sleepCommand());
    }

    public static Command fromInitToSecondZone() {
        return new SequentialCommandGroup(
                StraightDrive.holonomicLidarDistance(50, 0, 180, 270, 1000, true),
                StraightDrive.holonomicLidarDistance(50, 0, 180, 90, 450, false),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 270, 90, 180, 350, false),
                sleepCommand(),
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand());
    }

    public static Command fromSecondZoneToInit() {
        return new SequentialCommandGroup(
                StandProud.byEnc(50, 1.5, MotorDirection.TURNLEFT),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 180, 180, 90, 1000, true),
                StraightDrive.holonomicLidarDistance(50, 180, 180, 270, 450, false),
                sleepCommand());
    }

    public static Command fromInitToStart() {
        return new SequentialCommandGroup(
                fromStartZoneToInit(),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 270, 270, 180, 200, false),
                StraightDrive.holonomicLidarEnc(50, 270, 270, 0.5),
                sleepCommand(),
                StraightDrive.holonomicLidarDistance(50, 180, 180, 270, 300, false),
                sleepCommand());
    }
}
