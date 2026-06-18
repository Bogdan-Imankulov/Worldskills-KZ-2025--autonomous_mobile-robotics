package frc.robot.subsystems;

import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.enums.MotorDirection;
import frc.robot.enums.ServoType;

import static frc.robot.RobotContainer.*;

/**
 * Centralized dashboard controls grouped into a single Sendable subsystem.
 * Exposes boolean properties with both getters and setters so they can be
 * toggled from Shuffleboard/SmartDashboard. Setter side-effects execute the
 * corresponding actions and then reset the flag to false.
 */
public class ControlsSubsystem extends SubsystemBase {

    // Backing fields that mirror the current dashboard toggle state.
    private volatile boolean resetEnc = false;

    private volatile boolean checkCenterPixelColor = false;
    private volatile boolean startCamera = true;

    private volatile boolean stopOpenCV = false;
    private volatile boolean restartOpenCV = false;
    private volatile boolean autoExecAutonomousCommands = true;


    private volatile double turnServoAngle = 0;
    private volatile double clawServoAngle = 0;
    private volatile double liftServoAngle = 0;
    private boolean hasLifted = false;

    @Override
    public void initSendable(SendableBuilder builder) {

        builder.addBooleanProperty("start Camera", () -> startCamera, (val) ->
        {
//            startCamera = val;
            if (!colorCamera.isInitialized() && startCamera) {
                colorCamera.init();
            }
            startCamera = false;
        });
        builder.addDoubleProperty("TURN SERVO", () -> turnServoAngle, value -> {
            servo.turnServo(ServoType.TURN, value);
            turnServoAngle = value;
        });
        builder.addDoubleProperty("CLAW SERVO", () -> clawServoAngle, value -> {
            servo.turnServo(ServoType.CLAW, value);
            clawServoAngle = value;
        });
        builder.addDoubleProperty("LIFT SERVO", () -> liftServoAngle, value -> {
            if (!hasLifted) {
                servo.turnServo(ServoType.LIFT, 180);
                hasLifted = true;
                return;

            }
            servo.turnServo(ServoType.LIFT, value);
            liftServoAngle = value;
        });
        builder.addDoubleProperty("EXTEND SERVO", servo::getExtendedSpeed, speed -> servo.extendServo(speed*100));
        builder.addBooleanProperty("AUTOEXEC", () -> autoExecAutonomousCommands, (val) -> autoExecAutonomousCommands = val);
        // Reset encoders
        builder.addBooleanProperty("reset enc", () -> resetEnc, (val) -> {
            resetEnc = val;
            if (resetEnc) {
                try {
                    titan.resetEnc();
                } catch (Exception e) {
                    log("[ControlsSubsystem] reset enc failed: " + e.getMessage());
                } finally {
                    resetEnc = false;
                }
            }
        });

        // OpenCV / CV subsystem
        builder.addBooleanProperty("check center pixel color", () -> checkCenterPixelColor, (val) -> {
            checkCenterPixelColor = val;
            if (checkCenterPixelColor) {
                try {
                    cvSubsystem.toggleCheckPixelColor();
                } catch (Exception e) {
                    log("[ControlsSubsystem] check center pixel color failed: " + e.getMessage());
                } finally {
                    checkCenterPixelColor = false;
                }
            }
        });

        builder.addBooleanProperty("restart openCV", () -> restartOpenCV, (val) -> {
            restartOpenCV = val;
            if (restartOpenCV) {
                try {
                    cvSubsystem.initStream();
                } catch (Exception e) {
                    log("[ControlsSubsystem] restart openCV failed: " + e.getMessage());
                } finally {
                    restartOpenCV = false;
                }
            }
        });

        builder.addBooleanProperty("stop openCV", () -> stopOpenCV, (val) -> {
            stopOpenCV = val;
            if (stopOpenCV) {
                try {
                    cvSubsystem.stop();
                } catch (Exception e) {
                    log("[ControlsSubsystem] stop openCV failed: " + e.getMessage());
                } finally {
                    stopOpenCV = false;
                }
            }
        });
    }

    public boolean getAutoExec() {
        return autoExecAutonomousCommands;
    }
}
