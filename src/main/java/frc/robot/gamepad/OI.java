/*----------------------------------------------------------------------------*/
/* Copyright (c) 2019 FIRST. All Rights Reserved.                             */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot.gamepad;

import edu.wpi.first.wpilibj.GenericHID.Hand;
import edu.wpi.first.wpilibj.XboxController;

/**
 * Operator interface: a thin wrapper over the Xbox controller that snapshots its
 * state once per loop ({@link #setControllerState()}) so the rest of the code can
 * read consistent button/stick values via the getters.
 */
public class OI {

	private final XboxController xboxStick = new XboxController(0);

	// Face buttons.
	private boolean yButton;
	private boolean xButton;
	private boolean bButton;
	private boolean aButton;
	// Bumpers and triggers.
	private boolean lBumper;
	private boolean rBumper;
	private double lTrigger;
	private double rTrigger;
	// Stick axes.
	private double lStickX;
	private double lStickY;
	private double rStickX;
	private double rStickY;
	// D-pad direction.
	private DPadDirection direction;

	public OI() {
		yButton = false;
		xButton = false;
		bButton = false;
		aButton = false;
		lBumper = false;
		rBumper = false;
		lTrigger = 0;
		rTrigger = 0;
		lStickX = 0;
		lStickY = 0;
		rStickX = 0;
		rStickY = 0;
		direction = DPadDirection.NONE;
	}

	/** Snapshots the full controller state; call once per loop before reading getters. */
	public void setControllerState() {
		setFrontButtons();
		setBackButtons();
		setSticks();
		direction = setDirections();
	}

	public void setFrontButtons() {
		yButton = xboxStick.getYButton();
		xButton = xboxStick.getXButton();
		bButton = xboxStick.getBButton();
		aButton = xboxStick.getAButton();
	}

	public void setBackButtons() {
		lBumper = xboxStick.getBumper(Hand.kLeft);
		rBumper = xboxStick.getBumper(Hand.kRight);
		lTrigger = xboxStick.getTriggerAxis(Hand.kLeft);
		rTrigger = xboxStick.getTriggerAxis(Hand.kRight);
	}

	public void setSticks() {
		lStickX = xboxStick.getX(Hand.kLeft);
		lStickY = xboxStick.getY(Hand.kLeft);
		rStickX = xboxStick.getX(Hand.kRight);
		rStickY = xboxStick.getY(Hand.kRight);
	}

	private DPadDirection setDirections() {
		int pov = xboxStick.getPOV();
		switch (pov) {
			case 0:
				return DPadDirection.UP;
			case 45:
				return DPadDirection.UP_RIGHT;
			case 90:
				return DPadDirection.RIGHT;
			case 135:
				return DPadDirection.DOWN_RIGHT;
			case 180:
				return DPadDirection.DOWN;
			case 225:
				return DPadDirection.DOWN_LEFT;
			case 270:
				return DPadDirection.LEFT;
			case 315:
				return DPadDirection.UP_LEFT;
			default:
				return DPadDirection.NONE; // POV == -1 or any other value
		}
	}

	public boolean getYButton() {
		return this.yButton;
	}

	public boolean getXButton() {
		return this.xButton;
	}

	public boolean getBButton() {
		return this.bButton;
	}

	public boolean getAButton() {
		return this.aButton;
	}

	public boolean getLBumper() {
		return this.lBumper;
	}

	public boolean getRBumper() {
		return this.rBumper;
	}

	public double getLTrigger() {
		return this.lTrigger;
	}

	public double getRTrigger() {
		return this.rTrigger;
	}

	public double getLStickX() {
		return this.lStickX;
	}

	public double getLStickY() {
		return this.lStickY;
	}

	public double getRStickX() {
		return this.rStickX;
	}

	public double getRStickY() {
		return this.rStickY;
	}

	public DPadDirection getDpadDirection() {
		return this.direction;
	}

	/** D-pad (POV hat) directions. */
	public enum DPadDirection {
		UP, UP_RIGHT, RIGHT, DOWN_RIGHT, DOWN, DOWN_LEFT, LEFT, UP_LEFT, NONE
	}
}
