package frc.robot.subsystems;

import com.studica.frc.Servo;
import com.studica.frc.ServoContinuous;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.enums.ServoType;

import static frc.robot.Constants.*;
import static frc.robot.RobotContainer.titan;

/**
 * Manipulator servos: claw, lift (the arm tilt), turn, plus the two continuous
 * servos for extension and the ball-drop arm.
 */
public class ServoSubsystem extends SubsystemBase {

    private final Servo turnServo;
    private final Servo clawServo;
    private final Servo liftServo;
    private final ServoContinuous armServo;
    private final ServoContinuous extendServo;

    // Index cycled by liftCycle()/clawCycle() to step through preset positions.
    private int liftIndex = 2;

    public ServoSubsystem() {
        turnServo = new Servo(TURN_SERVO - SERVO_PORT_OFFSET);
        clawServo = new Servo(CLAW_SERVO - SERVO_PORT_OFFSET);
        liftServo = new Servo(LIFT_SERVO - SERVO_PORT_OFFSET);
        liftServo.setAngle(180);
        extendServo = new ServoContinuous(EXTEND_SERVO - SERVO_PORT_OFFSET);
        armServo = new ServoContinuous(17 - SERVO_PORT_OFFSET);
    }

    public void turnArmServo(double speed) {
        armServo.set(speed / 100);
    }

    public void stopArmServo() {
        armServo.set(0);
    }

    /** Drives the extension servo, respecting the extend limit switches. */
    public double extendServo(double speed) {
        speed /= 100;
        if (speed > 0 && titan.getExtendHighSwitch()) {
            speed = 0;
        }
        if (speed < 0 && titan.getExtendLowSwitch()) {
            speed = 0;
        }
        extendServo.setSpeed(speed);
        return speed;
    }

    public double getExtendedSpeed() {
        return extendServo.getSpeed();
    }

    @Override
    public void periodic() {
    }

    public void turnServo(ServoType servoType, double angle) {
        switch (servoType) {
            case TURN:
                turnServo.setAngle(angle);
                break;
            case CLAW:
                clawServo.setAngle(angle);
                break;
            case LIFT:
                liftServo.setAngle(angle);
                break;
            default:
                break;
        }
    }

    public double getPosition(ServoType servoType) {
        double result = 0;
        switch (servoType) {
            case TURN:
                result = turnServo.getAngle();
                break;
            case CLAW:
                result = clawServo.getAngle();
                break;
            case LIFT:
                result = liftServo.getAngle();
                break;
            default:
                break;
        }
        return result;
    }

    /** Steps the lift servo to the next preset position (self -> ground -> shelf). */
    public void liftCycle() {
        switch (liftIndex) {
            case -1:
                liftServo.setAngle(LIFT_TO_SELF);
                liftIndex++;
                break;
            case 0:
                liftServo.setAngle(LIFT_TO_GROUND);
                liftIndex++;
                break;
            case 1:
                liftServo.setAngle(LIFT_TO_SHELF);
                liftIndex = 0;
                break;
        }
    }

    /** Steps the claw servo to the next preset position (open -> half -> closed). */
    public void clawCycle() {
        switch (liftIndex) {
            case 0:
                clawServo.setAngle(CLAW_OPENED);
                liftIndex++;
                break;
            case 1:
                clawServo.setAngle(CLAW_HALF_OPENED);
                liftIndex++;
                break;
            case 2:
                clawServo.setAngle(CLAW_HALF_CLOSED);
                liftIndex++;
                break;
            case 3:
                clawServo.setAngle(CLAW_CLOSED);
                liftIndex = 0;
                break;
        }
    }
}
