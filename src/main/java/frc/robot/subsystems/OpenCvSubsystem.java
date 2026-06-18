package frc.robot.subsystems;

import edu.wpi.cscore.CvSink;
import edu.wpi.cscore.CvSource;
import edu.wpi.cscore.UsbCamera;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.enums.DetectorType;
import frc.robot.exceptions.WrongDetectorTypeException;
import frc.robot.utils.ColorObjectDetector;
import frc.robot.utils.ObjectDetector;
import org.opencv.core.Mat;
import org.opencv.core.Scalar;
import org.opencv.core.Point;

import java.util.HashMap;
import java.util.Map;
import java.util.ArrayList;
import java.util.List;

import static frc.robot.RobotContainer.log;

/**
 * On-RoboRIO HSV color-blob detection over a USB camera. This is the secondary
 * (legacy) vision path; the primary one is {@link ColorCameraSubsystem} (YOLO).
 * The capture loop runs on its own daemon thread and is started/stopped from the
 * dashboard via {@link ControlsSubsystem}.
 */
public class OpenCvSubsystem {

    private Thread cameraThread;
    private volatile boolean running = false;
    private volatile boolean checkCenterColor = false;
    private static final String CAM_NAME = "OpenCv";
    private volatile boolean cameraInitialized = false;
    private CvSource outputStream;
    private CvSink sink;
    private final List<ColorObjectDetector> detectors = new ArrayList<>();
    private final Map<DetectorType, Boolean> enabledDetectors = new HashMap<>();
    private volatile List<Point> lastCenterPoints256 = new ArrayList<>();

    public OpenCvSubsystem() {
    }

    public synchronized void initStream() {
        // Don't start a second thread if one is already running.
        if (running && cameraThread != null && cameraThread.isAlive()) {
            log("Camera thread already running");
            return;
        }

        // Initialize the camera only once.
        if (!cameraInitialized) {
            UsbCamera camera = CameraServer.getInstance().startAutomaticCapture(CAM_NAME, 0);
            camera.setResolution(640, 480);
            camera.setFPS(30);
            sink = CameraServer.getInstance().getVideo();
            outputStream = CameraServer.getInstance().putVideo(CAM_NAME, 640, 480);
            cameraInitialized = true;
        }

        startCameraThread();
    }

    private void startCameraThread() {
        running = true;

        cameraThread = new Thread(() -> {
            log("Camera thread started");
            Mat mat = new Mat();

            while (running) {
                try {
                    // Grab a frame.
                    if (sink.grabFrame(mat) == 0) {
                        continue; // grab error
                    }

                    // Optionally inspect the center pixel color.
                    if (checkCenterColor) {
                        Scalar bgr = ObjectDetector.getPixelColor(mat, mat.width() / 2, mat.height() / 2);
                        SmartDashboard.putString("CentPxColor BGR:", String.valueOf(bgr));
                        Scalar hsv = ObjectDetector.convertRGBtoHSV(bgr);
                        SmartDashboard.putString("CentPxColor HSV:", String.valueOf(hsv));
                    }

                    // Collect centers from all enabled detectors, scaled into a 256x256 frame.
                    lastCenterPoints256 = new ArrayList<>();
                    double smallResolution = 256.0;
                    for (Map.Entry<DetectorType, Boolean> entry : enabledDetectors.entrySet()) {
                        if (entry.getValue()) {
                            mat = processFrame(mat, entry.getKey());
                            ColorObjectDetector det = getDetectorByType(entry.getKey());
                            if (det != null) {
                                List<Point> centers = det.getLastCenterPoints();
                                if (centers != null && !centers.isEmpty()) {
                                    double scaleX = smallResolution / mat.cols();
                                    double scaleY = smallResolution / mat.rows();
                                    for (Point p : centers) {
                                        if (p != null) {
                                            int x256 = (int) Math.round(p.x * scaleX);
                                            int y256 = (int) Math.round(p.y * scaleY);
                                            lastCenterPoints256.add(new Point(x256, y256));
                                        }
                                    }
                                }
                            }
                            SmartDashboard.putString("Detected object : ", String.valueOf(entry.getKey()));
                        }
                    }

                    SmartDashboard.putNumber("CV points count", lastCenterPoints256.size());
                    outputStream.putFrame(mat);

                } catch (Exception e) {
                    System.err.println("Error in camera thread: " + e.getMessage());
                    e.printStackTrace();
                }
            }

            // Release resources on stop.
            mat.release();
            log("Camera thread stopped");
        }, "CameraThread");

        cameraThread.setDaemon(true); // thread dies with the program
        cameraThread.start();
    }

    public Mat processFrame(Mat frame, DetectorType detectorType) {
        ColorObjectDetector detector = getDetectorByType(detectorType);
        if (detector == null) {
            throw new WrongDetectorTypeException("Detector type not found");
        }
        // Detect and draw on the frame; centers are stored inside the detector.
        return detector.detectObject(frame, new Scalar(255, 0, 180));
    }

    private ColorObjectDetector getDetectorByType(DetectorType detectorType) {
        for (ColorObjectDetector d : detectors) {
            if (d.getDetectorType() == detectorType) {
                return d;
            }
        }
        return null;
    }

    /** Stops the camera thread. */
    public synchronized void stop() {
        if (!running) {
            log("Camera thread is not running");
            return;
        }

        log("Stopping camera thread...");
        running = false;

        if (cameraThread != null) {
            try {
                cameraThread.join(2000); // wait up to 2 seconds
                if (cameraThread.isAlive()) {
                    System.err.println("Camera thread did not stop in time");
                    cameraThread.interrupt();
                }
            } catch (InterruptedException e) {
                System.err.println("Interrupted while waiting for camera thread to stop");
                Thread.currentThread().interrupt();
            }
        }
    }

    /** Restarts the camera thread. */
    public synchronized void restart() {
        log("Restarting camera...");
        stop();
        initStream();
    }

    public synchronized boolean isRunning() {
        return running && cameraThread != null && cameraThread.isAlive();
    }

    public synchronized void toggleCheckPixelColor() {
        checkCenterColor = !checkCenterColor;
        log("Check center color: " + checkCenterColor);
    }

    public void addColors(DetectorType detector, Scalar lower, Scalar upper) {
        detectors.removeIf(d -> d.getDetectorType() == detector);
        detectors.add(new ColorObjectDetector(lower, upper, detector));
    }

    public void enableDetector(DetectorType detector) {
        enabledDetectors.put(detector, true);
        log("Detector enabled: " + detector);
    }

    public void disableDetector(DetectorType detector) {
        enabledDetectors.put(detector, false);
        log("Detector disabled: " + detector);
    }

    public List<Point> getCenterPoints() {
        return lastCenterPoints256;
    }

    /** Releases all resources (call on shutdown). */
    public synchronized void cleanup() {
        stop();
        if (sink != null) {
            sink.close();
        }
        if (outputStream != null) {
            outputStream.close();
        }
        cameraInitialized = false;
        log("OpenCV subsystem cleaned up");
    }
}
