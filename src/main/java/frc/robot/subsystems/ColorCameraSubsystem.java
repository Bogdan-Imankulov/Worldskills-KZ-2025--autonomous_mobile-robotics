package frc.robot.subsystems;

import com.google.gson.Gson;
import edu.wpi.cscore.CvSource;
import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.Sendable;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.opencv.core.*;
import org.opencv.imgcodecs.Imgcodecs;

import java.io.*;
import java.net.*;
import java.nio.ByteBuffer;
import java.util.*;
import java.util.concurrent.ConcurrentHashMap;
import java.util.stream.Collectors;

import static frc.robot.RobotContainer.log;
import static frc.robot.RobotContainer.round2;

/**
 * Receives YOLO vision results over UDP from a Raspberry-Pi Python service
 * (see {@code deploy/cfo_ncnn_nettables.py}).
 *
 * <p>The Python script sends detection results on port {@value #RESULTS_PORT} and
 * fragmented video frames on port {@value #VIDEO_PORT}. This subsystem reassembles
 * the frames, publishes them to the CameraServer and pushes detections to the dashboard.
 */
public class ColorCameraSubsystem extends SubsystemBase {
    private CvSource outputStream;

    // UDP receiver for detection results.
    private DatagramSocket resultsSocket;
    private static final int RESULTS_PORT = 5801;

    // UDP receiver for video frames.
    private DatagramSocket videoSocket;
    private static final int VIDEO_PORT = 5803;

    private Thread resultsThread;
    private Thread videoThread;
    private volatile boolean isRunning = false;

    // Current detections.
    private List<Detection> detections = new ArrayList<>();
    private final Object detectionsLock = new Object();

    // Results statistics.
    private long lastUpdateTime = System.currentTimeMillis();
    private int updateCount = 0;
    private double currentFPS = 0.0;

    // Video statistics.
    private int videoFrameCount = 0;
    private long lastVideoUpdate = System.currentTimeMillis();
    private double videoFPS = 0.0;

    // Buffers used to reassemble frames from UDP packets.
    private final Map<Integer, FrameBuffer> frameBuffers = new ConcurrentHashMap<>();
    private static final int MAX_BUFFER_AGE_MS = 1000;

    // Frame counter for unique frame identification.
    private int frameCounter = 0;

    private boolean isInitialized = false;
    private final int maximumObjectsThreshold = 8;
    // Previous detection count, used to clear stale dashboard entries.
    private int previousDetectionCount = 0;
    private final Timer timer = new Timer();

    public boolean isInitialized() {
        return isInitialized;
    }

    /** A single YOLO detection. Sortable by class name, then left-to-right by center X. */
    public static class Detection implements Sendable, Comparable<Detection> {

        public String className;
        public double confidence;
        public int x, y, width, height;
        public int centerX, centerY;
        public int classId;
        public double timestamp;

        public Detection(String className, double confidence, int x, int y,
                         int width, int height, int centerX, int centerY, int classId) {
            this.className = className;
            this.confidence = confidence;
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
            this.centerX = centerX;
            this.centerY = centerY;
            this.classId = classId;
            this.timestamp = Timer.getFPGATimestamp();
        }

        public static Detection createBlankDetection() {
            return new Detection("_blank", -1, -1, -1, -1, -1, -1, -1, -1);
        }

        @Override
        public String toString() {
            return String.format("%s (%.2f) at [%d,%d] size %dx%d center [%d,%d] timestamp %.2f",
                    className, confidence, x, y, width, height, centerX, centerY, timestamp);
        }

        @Override
        public void initSendable(SendableBuilder builder) {
            builder.addStringProperty("a_class", () -> className, null);
            builder.addDoubleProperty("confidence", () -> confidence, null);
            builder.addDoubleProperty("x", () -> x, null);
            builder.addDoubleProperty("y", () -> y, null);
            builder.addDoubleProperty("width", () -> width, null);
            builder.addDoubleProperty("height", () -> height, null);
            builder.addDoubleProperty("centerX", () -> centerX, null);
            builder.addDoubleProperty("centerY", () -> centerY, null);
            builder.addDoubleProperty("classId", () -> classId, null);
            builder.addDoubleProperty("timestamp", () -> round2(timestamp), null);
        }

        @Override
        public int compareTo(Detection o) {
            int classCompare = this.className.compareTo(o.className);
            if (classCompare != 0) {
                return classCompare;
            }
            return this.centerX - o.centerX;
        }
    }

    /** Accumulates the UDP packets that make up a single video frame. */
    private static class FrameBuffer {
        byte[][] packets;
        boolean[] received;
        int totalPackets;
        long timestamp;
        int receivedCount = 0;

        public FrameBuffer(int totalPackets) {
            this.totalPackets = totalPackets;
            this.packets = new byte[totalPackets][];
            this.received = new boolean[totalPackets];
            this.timestamp = System.currentTimeMillis();
        }

        public void addPacket(int packetId, byte[] data) {
            if (packetId >= 0 && packetId < totalPackets && !received[packetId]) {
                packets[packetId] = data;
                received[packetId] = true;
                receivedCount++;
            }
        }

        public boolean isComplete() {
            return receivedCount == totalPackets;
        }

        public byte[] assembleFrame() {
            if (!isComplete()) {
                return null;
            }
            int totalSize = 0;
            for (byte[] packet : packets) {
                totalSize += packet.length;
            }
            byte[] frame = new byte[totalSize];
            int offset = 0;
            for (byte[] packet : packets) {
                System.arraycopy(packet, 0, frame, offset, packet.length);
                offset += packet.length;
            }
            return frame;
        }

        public boolean isExpired() {
            return System.currentTimeMillis() - timestamp > MAX_BUFFER_AGE_MS;
        }
    }

    public ColorCameraSubsystem() {
    }

    public void init() {
        isInitialized = true;
        log("ColorCameraSubsystem initializing...");

        // CvSource used to publish the received video.
        outputStream = CameraServer.getInstance().putVideo("YOLO Output", 320, 320);
        log("CvSource created");

        startUDPReceiver();
        startVideoReceiver();

        log("ColorCameraSubsystem initialized");
        timer.reset();
    }

    private void startUDPReceiver() {
        try {
            resultsSocket = new DatagramSocket(RESULTS_PORT);
            resultsSocket.setSoTimeout(100);
            isRunning = true;

            resultsThread = new Thread(this::receiveResultsLoop, "YOLO-Results-Receiver");
            resultsThread.setDaemon(true);
            resultsThread.start();

            log("UDP results receiver started on port " + RESULTS_PORT);
        } catch (SocketException e) {
            System.err.println("Failed to start UDP results receiver: " + e.getMessage());
        }
    }

    private void startVideoReceiver() {
        try {
            videoSocket = new DatagramSocket(VIDEO_PORT);
            videoSocket.setSoTimeout(100);

            videoThread = new Thread(this::receiveVideoLoop, "YOLO-Video-Receiver");
            videoThread.setDaemon(true);
            videoThread.start();

            log("UDP video receiver started on port " + VIDEO_PORT);
        } catch (SocketException e) {
            System.err.println("Failed to start UDP video receiver: " + e.getMessage());
        }
    }

    private void receiveResultsLoop() {
        byte[] buffer = new byte[4096];
        DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
        int noDataCounter = 0;

        while (isRunning && !Thread.interrupted()) {
            try {
                resultsSocket.receive(packet);
                String message = new String(packet.getData(), 0, packet.getLength());

                noDataCounter = 0;
                updateCount++;

                if (message.startsWith("FRAME:")) {
                    parseDetections(message);
                } else if (message.equals("NO_DETECTIONS")) {
                    clearDetections();
                }

                // Recompute updates-per-second once a second.
                long now = System.currentTimeMillis();
                if (now - lastUpdateTime >= 1000) {
                    currentFPS = updateCount / ((now - lastUpdateTime) / 1000.0);
                    SmartDashboard.putNumber("YOLO Updates/sec", currentFPS);
                    updateCount = 0;
                    lastUpdateTime = now;
                }

            } catch (SocketTimeoutException e) {
                noDataCounter++;
                if (noDataCounter > 30) {
                    synchronized (detectionsLock) {
                        if (!detections.isEmpty()) {
                            clearDetections();
                        }
                    }
                    noDataCounter = 0;
                }
            } catch (IOException e) {
                if (isRunning) {
                    System.err.println("UDP receive error: " + e.getMessage());
                }
            }
        }
    }

    private void receiveVideoLoop() {
        byte[] buffer = new byte[65536];
        DatagramPacket packet = new DatagramPacket(buffer, buffer.length);
        long lastCleanup = System.currentTimeMillis();

        while (isRunning && !Thread.interrupted()) {
            try {
                videoSocket.receive(packet);

                // Header: packet_id (4 bytes) + total_packets (4 bytes).
                if (packet.getLength() < 8) {
                    continue;
                }

                ByteBuffer headerBuffer = ByteBuffer.wrap(packet.getData(), 0, 8);
                int packetId = headerBuffer.getInt();
                int totalPackets = headerBuffer.getInt();

                // Payload (without the header).
                int dataLength = packet.getLength() - 8;
                byte[] data = new byte[dataLength];
                System.arraycopy(packet.getData(), 8, data, 0, dataLength);

                // Use a frame counter for unique identification; bump it on each new frame's first packet.
                if (packetId == 0) {
                    frameCounter++;
                }
                int frameId = frameCounter;

                FrameBuffer frameBuffer = frameBuffers.computeIfAbsent(
                        frameId, k -> new FrameBuffer(totalPackets));
                frameBuffer.addPacket(packetId, data);

                if (frameBuffer.isComplete()) {
                    byte[] frameData = frameBuffer.assembleFrame();
                    if (frameData != null) {
                        processFrame(frameData);
                    }
                    frameBuffers.remove(frameId);
                }

                // Periodically drop stale buffers.
                long now = System.currentTimeMillis();
                if (now - lastCleanup > 1000) {
                    cleanupExpiredBuffers();
                    lastCleanup = now;
                }

            } catch (SocketTimeoutException e) {
                // No data, normal.
            } catch (Exception e) {
                if (isRunning) {
                    System.err.println("Video receive error: " + e.getMessage());
                }
            }
        }
    }

    private void cleanupExpiredBuffers() {
        frameBuffers.entrySet().removeIf(entry -> entry.getValue().isExpired());
    }

    private void processFrame(byte[] jpegData) {
        try {
            Mat frame = Imgcodecs.imdecode(new MatOfByte(jpegData), Imgcodecs.IMREAD_COLOR);
            if (frame != null && !frame.empty()) {
                outputStream.putFrame(frame);
                frame.release();

                videoFrameCount++;
                long now = System.currentTimeMillis();
                if (now - lastVideoUpdate >= 1000) {
                    videoFPS = videoFrameCount / ((now - lastVideoUpdate) / 1000.0);
                    SmartDashboard.putNumber("YOLO Video FPS", videoFPS);
                    videoFrameCount = 0;
                    lastVideoUpdate = now;
                }
            }
        } catch (Exception e) {
            System.err.println("Frame processing error: " + e.getMessage());
        }
    }

    private void parseDetections(String line) {
        try {
            List<Detection> newDetections = new ArrayList<>();

            // Format: FRAME:N |class conf x y w h centerX centerY | ...
            String[] parts = line.split(" \\|");
            for (int i = 1; i < parts.length; i++) {
                String[] detParts = parts[i].split(" ");
                if (detParts.length >= 8) {
                    String className = detParts[0];
                    double confidence = Double.parseDouble(detParts[1]);
                    int x = Integer.parseInt(detParts[2]);
                    int y = Integer.parseInt(detParts[3]);
                    int w = Integer.parseInt(detParts[4]);
                    int h = Integer.parseInt(detParts[5]);
                    int centerX = Integer.parseInt(detParts[6]);
                    int centerY = Integer.parseInt(detParts[7]);
                    String[] classNames = getNamesFromJson();
                    int classId = -1;
                    for (int index = 0; index < classNames.length; index++) {
                        if (className.equalsIgnoreCase(classNames[index])) {
                            classId = index;
                        }
                    }
                    newDetections.add(new Detection(className, confidence, x, y, w, h,
                            centerX, centerY, classId));
                }
            }

            // Sort detections: by class first, then left to right.
            newDetections = newDetections.stream().sorted().collect(Collectors.toList());

            synchronized (detectionsLock) {
                detections.clear();
                detections.addAll(newDetections);

                SmartDashboard.putNumber("Detection Count", detections.size());

                if (!detections.isEmpty()) {
                    SmartDashboard.putString("YOLO Status",
                            String.format("Detected %d object(s) (%.2f)", detections.size(), Timer.getFPGATimestamp()));

                    for (int i = 0; i < detections.size(); i++) {
                        SmartDashboard.putData("Detection " + (i + 1), detections.get(i));
                    }
                    // Pad the remaining dashboard slots with blank detections.
                    if (detections.size() < maximumObjectsThreshold) {
                        for (int i = detections.size(); i < maximumObjectsThreshold; i++) {
                            SmartDashboard.putData("Detection " + (i + 1), Detection.createBlankDetection());
                        }
                    }
                } else {
                    SmartDashboard.putString("YOLO Status", String.format("No objects detected (%.2f)", Timer.getFPGATimestamp()));
                }

                previousDetectionCount = detections.size();
            }
        } catch (Exception e) {
            System.err.println("Error parsing detections: " + e.getMessage());
        }
    }

    private String[] getNamesFromJson() {
        Gson gson = new Gson();
        String[] names = new String[0];
        try (FileReader reader = new FileReader("/home/lvuser/deploy/classes.json")) {
            names = gson.fromJson(reader, String[].class);
        } catch (IOException e) {
            e.printStackTrace();
        }
        return names;
    }

    private void clearDetections() {
        synchronized (detectionsLock) {
            for (int i = 0; i < previousDetectionCount; i++) {
                SmartDashboard.delete("Detection " + (i + 1));
            }
            detections.clear();
            SmartDashboard.putString("YOLO Status", String.format("Waiting for data... (%.2f)", Timer.getFPGATimestamp()));
            SmartDashboard.putNumber("Detection Count", 0);
            previousDetectionCount = 0;
        }
    }

    public List<Detection> getDetections() {
        synchronized (detectionsLock) {
            return new ArrayList<>(detections);
        }
    }

    public Detection getFirstDetection() {
        synchronized (detectionsLock) {
            return detections.get(0);
        }
    }

    public boolean hasDetections() {
        synchronized (detectionsLock) {
            return !detections.isEmpty();
        }
    }

    public int getDetectionCount() {
        synchronized (detectionsLock) {
            return detections.size();
        }
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        if (timer.hasElapsed(2.5)) {
            builder.addStringProperty("YOLO Objects", () -> String.valueOf(getDetectionCount()), null);
            builder.addStringProperty("YOLO Active", () -> String.valueOf(hasDetections()), null);
            timer.reset();
        }
    }

    public void close() {
        log("Closing ColorCameraSubsystem...");
        isRunning = false;

        if (resultsThread != null) {
            resultsThread.interrupt();
            try {
                resultsThread.join(1000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        if (videoThread != null) {
            videoThread.interrupt();
            try {
                videoThread.join(1000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        if (resultsSocket != null && !resultsSocket.isClosed()) {
            resultsSocket.close();
        }
        if (videoSocket != null && !videoSocket.isClosed()) {
            videoSocket.close();
        }

        frameBuffers.clear();
        log("ColorCameraSubsystem closed");
    }
}
