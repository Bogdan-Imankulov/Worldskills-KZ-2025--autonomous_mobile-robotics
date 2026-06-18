package frc.robot.subsystems;

import com.kauailabs.navx.frc.AHRS;
import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class NavXSubsystem extends SubsystemBase {

	private final AHRS navx;

	public NavXSubsystem() {
		navx = new AHRS(SPI.Port.kMXP, (byte) 50);
	}

	public double getRotationZ() {
        return navx.getYaw();
	}

	public void resetRotationZ(){
		navx.reset();
	}

    @Override
    public void periodic() {
        SmartDashboard.putNumber("NavX rotation z", getRotationZ());
    }

    public void calibrate() {
        navx.calibrate();
    }

    public boolean isCalibrating() {
        return navx.isCalibrating();
    }
}
