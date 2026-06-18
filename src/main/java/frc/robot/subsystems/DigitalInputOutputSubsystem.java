package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import static frc.robot.RobotContainer.titan;

/** Start button input and status LED output. */
public class DigitalInputOutputSubsystem extends SubsystemBase {

	private final DigitalInput startButton;

	public DigitalInputOutputSubsystem() {
		startButton = new DigitalInput(Constants.START_BUTTON);
	}

	public boolean isStartButtonPressed() {
		return startButton.get();
	}

	@Override
	public void initSendable(SendableBuilder builder) {
		builder.addBooleanProperty("button start", this::isStartButtonPressed, null);
	}
}
