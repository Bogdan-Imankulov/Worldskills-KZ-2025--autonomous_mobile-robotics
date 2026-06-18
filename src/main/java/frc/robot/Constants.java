/*----------------------------------------------------------------------------*/
/* Copyright (c) 2018-2019 FIRST. All Rights Reserved.                        */
/* Open Source Software - may be modified and shared by FRC teams. The code   */
/* must be accompanied by the FIRST BSD license file in the root directory of */
/* the project.                                                               */
/*----------------------------------------------------------------------------*/

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean constants. This class should not be used for any other
 * purpose. All constants should be declared globally (i.e. public static). Do
 * not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the constants are needed, to reduce verbosity.
 */
public final class Constants {

	public static final int TITAN_ID = 42;

    private static final int ACTUAL_LEFT = 0;
    private static final int ACTUAL_RIGHT = 1;
    private static final int ACTUAL_BACK = 2;

    // MOTOR CONSTANTS
    public static final boolean threeWheels = true;
	public static final int LEFT_MOTOR = ACTUAL_LEFT;
	public static final int RIGHT_MOTOR = ACTUAL_RIGHT;
	public static final int BACK_MOTOR = ACTUAL_BACK;
	public static final int LIFT_MOTOR = 3;
    public static final double STAND_PROUD_DEAD_BAND = 0.7;
    public static final double STRAIGHT_DRIVE_DEAD_BAND = 1;

    // SERVO CONSTANTS
    public static final int EXTEND_SERVO = 18;
    public static final int TURN_SERVO = 19;
    public static final int CLAW_SERVO = 20;
    public static final int LIFT_SERVO = 21;
    public static final int SERVO_PORT_OFFSET = 12;


   public static final int CLAW_OPENED = 0;
   public static final int CLAW_HALF_OPENED = 85;
   public static final int CLAW_HALF_CLOSED = 100;
   public static final int CLAW_CLOSED = 130;

   public static final int LIFT_TO_SELF = 0;
   public static final int LIFT_TO_GROUND = 90;
   public static final int LIFT_TO_SHELF = 180;

    public static final int FIRST_STORAGE = 134;
    public static final int SECOND_STORAGE = 190;


    //18 19 20 21
    //4 1
    //3 2


    // DRIVE CONSTANTS
	public static final int SPEED = 70;
	public static final int MIN_SPEED = 40;
	public static final int MIN_TURN_SPEED = threeWheels ? 15 : 45;

    // SENSORS CONSTANTS
    public static final int FRONT_SONIC_PING = 7;
    public static final int FRONT_SONIC_ECHO = FRONT_SONIC_PING -1;
    public static final int BACK_SONIC_PING = 3;
    public static final int BACK_SONIC_ECHO = BACK_SONIC_PING -1;
    public static final int FRONT_SHARP_PORT = 0;
    public static final int BACK_SHARP_PORT = 1;

    public static final double EMA_COEF_SONIC = 0.08;
    public static final double EMA_COEF_SHARP = 0.025;
    public static final int SONIC_CACHE_SIZE = 20;
    public static final int SHARP_CACHE_SIZE = 45;

    // DIO CONSTANTS
    public static final int START_BUTTON = 8;
    public static final int START_LED = 1;
    public static final int STOP_LED = 0;

    // ENCODER CONSTANTS
	public static final int WHEEL_RADIUS = 51;
	// Encoder pulses per rotation of motor shaft
	public static final int PULSE_PER_ROTATION = 1464;
	// Gear ratio between motor shaft and output shaft
	public static final double GEAR_RATIO = 1 / 1;
	// Pulse per rotation combined with gear ratio
	public static final double ENCODER_PULSE_RATIO = PULSE_PER_ROTATION * GEAR_RATIO;
	// Distance per tick
	public static final double DISTANCE_PER_TICK = (Math.PI * 2 * WHEEL_RADIUS) / ENCODER_PULSE_RATIO;

	public static final double DISTANCE_PER_ROTATION = DISTANCE_PER_TICK * PULSE_PER_ROTATION;


    // CAMERA CONSTANTS
	public static final double FOV_W = 79.0;
	public static final double FOV_H = 62.0;
}
