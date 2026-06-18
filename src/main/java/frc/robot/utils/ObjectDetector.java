package frc.robot.utils;

import frc.robot.enums.DetectorType;
import frc.robot.enums.Shape;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;

import static frc.robot.RobotContainer.log;

/**
 * Base class for HSV color-blob detection on the RoboRIO. Holds an HSV range,
 * finds contours of that color in a frame and classifies their shape.
 */
public class ObjectDetector {
    protected Scalar lowerColor;
    protected Scalar upperColor;
    protected DetectorType detectorType;
    protected Mat mask;
    // All detected centers in the last frame (in the detector's source frame coordinates).
    protected volatile List<Point> lastCenterPoints = new ArrayList<>();

    /**
     * @param lowerColor lower HSV bound
     * @param upperColor upper HSV bound
     */
    public ObjectDetector(Scalar lowerColor, Scalar upperColor, DetectorType detectorType) {
        this.lowerColor = lowerColor;
        this.upperColor = upperColor;
        this.mask = new Mat();
        this.detectorType = detectorType;
    }

    /** Returns the BGR color of a single pixel, or null if the coordinates are out of bounds. */
    public static Scalar getPixelColor(Mat frame, int x, int y) {
        if (x >= 0 && x < frame.cols() && y >= 0 && y < frame.rows()) {
            double[] colorValues = frame.get(y, x); // OpenCV indexes as (row, col) = (y, x)
            return new Scalar(colorValues);
        }
        return null;
    }

    /** Converts a single BGR color to HSV (H:0-179, S:0-255, V:0-255). */
    public static Scalar convertRGBtoHSV(Scalar bgrColor) {
        Mat bgrMat = new Mat(1, 1, CvType.CV_8UC3);
        bgrMat.setTo(bgrColor);

        Mat hsvMat = new Mat();
        Imgproc.cvtColor(bgrMat, hsvMat, Imgproc.COLOR_BGR2HSV);

        double[] hsvValues = hsvMat.get(0, 0);
        Scalar hsvColor = new Scalar(hsvValues);

        bgrMat.release();
        hsvMat.release();

        return hsvColor;
    }

    /**
     * Finds contours of {@link #lowerColor}..{@link #upperColor} colored objects in the frame.
     *
     * @param frame    input frame (BGR)
     * @param colorBGR base color used to draw the first contour
     * @return list of detected contours wrapped in {@link ObjectInfo}
     */
    protected List<ObjectInfo> findContours(Mat frame, Scalar colorBGR, DetectorType detectorType) throws IndexOutOfBoundsException {
        // Convert to HSV and smooth slightly to reduce noise.
        Mat hsvImage = new Mat();
        Imgproc.cvtColor(frame, hsvImage, Imgproc.COLOR_BGR2HSV);
        Imgproc.GaussianBlur(hsvImage, hsvImage, new Size(5, 5), 0);

        // Build the color mask and clean it up morphologically.
        Core.inRange(hsvImage, lowerColor, upperColor, mask);
        Mat kernel = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3, 3));
        Imgproc.erode(mask, mask, kernel);
        Imgproc.dilate(mask, mask, kernel);

        // Find contours.
        List<MatOfPoint> contours = new ArrayList<>();
        Mat hierarchy = new Mat();
        Imgproc.findContours(mask, contours, hierarchy, Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
        List<ObjectInfo> resultContours = new ArrayList<>();
        if (!contours.isEmpty()) {
            contours = contours.stream().filter(mat -> Imgproc.contourArea(mat) > 250).collect(Collectors.toList());
            String color = "";
            if (upperColor.val[0] == 110) {
                color = "blue";
            } else if (upperColor.val[0] == 65) {
                color = "green";
            } else if (upperColor.val[0] == 40) {
                color = "yellow";
            }
            for (int i = 0; i < contours.size(); i++) {
                MatOfPoint contour = contours.get(i);
                Scalar colorToDraw = colorBGR;
                if (i == 1) {
                    colorToDraw = new Scalar(0, 255, 0);
                } else if (i == 2) {
                    colorToDraw = new Scalar(255, 255, 0);
                } else if (i == 3) {
                    colorToDraw = new Scalar(255, 0, 255);
                }
                Shape detectedShape = detectShape(contour);
                resultContours.add(new ObjectInfo(contour, detectedShape, detectorType, colorToDraw));
                log("Shape: " + color + " " + detectedShape + "  " + i + " th contour        " + System.currentTimeMillis());
            }
        }

        hsvImage.release();
        hierarchy.release();
        kernel.release();

        return resultContours;
    }

    /**
     * Classifies the shape of a contour by its number of approximated vertices and circularity.
     *
     * @param contour object contour
     * @return recognized shape
     */
    public Shape detectShape(MatOfPoint contour) {
        // Filter out noise by minimum area.
        double area = Imgproc.contourArea(contour);
        if (area < 100) {
            log("Area too small, returning UNKNOWN");
            return Shape.UNKNOWN;
        }

        // Approximate the contour into a polygon.
        MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
        MatOfPoint2f approx = new MatOfPoint2f();
        double perimeter = Imgproc.arcLength(contour2f, true);
        double epsilon = 0.01 * perimeter; // best empirical value ~0.005-0.01
        Imgproc.approxPolyDP(contour2f, approx, epsilon, true);

        int vertices = (int) approx.total();
        double circularity = calculateCircularity(contour);

        if (vertices == 3) {
            log("Detected: TRIANGLE (3 vertices)");
            contour2f.release();
            approx.release();
            return Shape.TRIANGLE;
        } else if (vertices == 4) {
            // Distinguish square from rectangle by aspect ratio.
            Rect rect = Imgproc.boundingRect(contour);
            double aspectRatio = (double) rect.width / rect.height;
            log("Aspect ratio: " + aspectRatio);
            contour2f.release();
            approx.release();
            if (Math.abs(aspectRatio - 1.0) < 0.2) {
                log("Detected: SQUARE (4 vertices + square ratio)");
                return Shape.SQUARE;
            } else {
                log("Detected: RECTANGLE (4 vertices)");
                return Shape.RECTANGLE;
            }
        } else if (vertices >= 5) {
            contour2f.release();
            approx.release();
            if (circularity > 0.8) {
                return Shape.CIRCLE;
            } else if (circularity > 0.7) {
                return Shape.SQUARE;
            } else {
                return Shape.TRIANGLE;
            }
        }

        contour2f.release();
        approx.release();
        log("Detected: UNKNOWN\n");
        return Shape.UNKNOWN;
    }

    /** Computes contour circularity (1.0 = perfect circle): 4π·area / perimeter². */
    private double calculateCircularity(MatOfPoint contour) {
        double area = Imgproc.contourArea(contour);
        double perimeter = Imgproc.arcLength(new MatOfPoint2f(contour.toArray()), true);
        if (perimeter == 0) return 0;
        return 4 * Math.PI * area / (perimeter * perimeter);
    }

    public DetectorType getDetectorType() {
        return detectorType;
    }

    public List<Point> getLastCenterPoints() {
        return lastCenterPoints;
    }
}
