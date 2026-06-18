package frc.robot.subsystems;

import com.studica.frc.Lidar;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static com.studica.frc.Lidar.ScanData;

/** Studica 2D Lidar: exposes distance (mm) for a given angle. */
public class LidarSubsystem extends SubsystemBase {
    private final Lidar lidar;

    public LidarSubsystem() {
        lidar = new Lidar(Lidar.Port.kUSB1);
        startScan();
    }

    public void startScan() {
        lidar.start();
    }

    public void stopScan() {
        lidar.stop();
    }

    public ScanData getData() {
        return lidar.getData();
    }

    /** @return distance (mm) at the given angle, or -1 if unavailable. */
    public double distance(int angle) {
        ScanData data = getData();
        if (data != null && data.distance != null && angle >= 0 && angle < data.distance.length) {
            return data.distance[angle];
        }
        return -1.0;
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addDoubleProperty("Lidar 0", () -> frc.robot.RobotContainer.round2(distance(0)), null);
        builder.addDoubleProperty("Lidar 90", () -> frc.robot.RobotContainer.round2(distance(90)), null);
        builder.addDoubleProperty("Lidar 180", () -> frc.robot.RobotContainer.round2(distance(180)), null);
        builder.addDoubleProperty("Lidar 270", () -> frc.robot.RobotContainer.round2(distance(270)), null);
    }
}
