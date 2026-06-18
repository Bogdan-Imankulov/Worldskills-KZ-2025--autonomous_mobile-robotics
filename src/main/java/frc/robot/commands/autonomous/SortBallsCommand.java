package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandBase;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.Labyrinth;

import static frc.robot.RobotContainer.*;

/**
 * Competition-time code (WorldSkills 2025): written ad-hoc for the specific arena
 * task (ball sorting), not part of the active robot routine. Kept for reference only.
 *
 * <p>Reads YOLO detections and dispatches per-color handling (drop yellow balls,
 * route blue/red), driving between zones via the {@link Labyrinth} segments.
 */
public class SortBallsCommand extends CommandBase {

    private final Timer timer = new Timer();
    private final boolean isReversed;
    private final int dropSpeed = 13;
    private Command delayCommand = new TimerCommand(4);
    private int yellowCounter = 0;

    private Command blueCommand = new SequentialCommandGroup(
            new ResetEnc(0),
            sleepCommand(),
            new LogCommand("Lidar blue ", "back"),
            sleepCommand(1),
            new DropBall(dropSpeed),
            sleepCommand(1),
            new ResetEnc(0),
            new LogCommand("Lidar blue ", "fwd")
    );

    private Command yellowCommand = new SequentialCommandGroup(
            Labyrinth.fromFirstZoneToInit(),
            Labyrinth.fromInitToSecondZone(),
            new SortBallsCommand(true)
    );

    public SortBallsCommand() {
        isReversed = false;
    }

    public SortBallsCommand(boolean isReversed) {
        this.isReversed = isReversed;
    }

    @Override
    public void initialize() {
        log("sort init");
    }

    @Override
    public void execute() {
        if (!colorCamera.hasDetections()) {
            log("no detections");
            return;
        }
        if (!delayCommand.isFinished() && delayCommand.isScheduled()) {
            return;
        } else if (delayCommand.isFinished()) {
            delayCommand = new TimerCommand(2.5).andThen(new LogCommand("sort", "delay"));
        }
        if (blueCommand.isFinished()) {
            blueCommand = new SequentialCommandGroup(
                    new ResetEnc(0),
                    sleepCommand(),
                    new LogCommand("Lidar blue ", "back"),
                    sleepCommand(1),
                    new DropBall(dropSpeed),
                    sleepCommand(1),
                    new ResetEnc(0),
                    new LogCommand("Lidar blue ", "fwd")
            );
        }

        if (yellowCommand.isFinished()) {
            yellowCommand = new SequentialCommandGroup(
                    Labyrinth.fromFirstZoneToInit(),
                    Labyrinth.fromInitToSecondZone(),
                    new SortBallsCommand(true)
            );
        }

        String className = colorCamera.getFirstDetection().className.toUpperCase().trim();
        timer.start();
        immediateLog(className);
        if (className.equals("YELLOW")) {
            if (yellowCounter < 2) {
                new DropBall(dropSpeed).schedule();
            } else {
                yellowCommand.schedule();
            }
            yellowCounter++;
            immediateLog("dropped yellow");
        }
        if (className.equals("BLUE") || className.equals("RED")) {
            immediateLog("dropped BLUE");
            blueCommand.schedule();
        }
        delayCommand.schedule();
        immediateLog("yellow counter " + yellowCounter);
    }

    @Override
    public void end(boolean interrupted) {
        log("sort end");
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
