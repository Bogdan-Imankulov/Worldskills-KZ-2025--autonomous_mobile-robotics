package frc.robot.exceptions;

public class WrongDetectorTypeException extends IllegalArgumentException{
    public WrongDetectorTypeException(String message) {
        super(message);
    }
}
