package frc.robot.utils;

import frc.robot.enums.DetectorType;
import frc.robot.enums.Shape;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Scalar;

/** Result of a single detected contour: its points, recognized shape and source color channel. */
public class ObjectInfo {
    private final Scalar colorToDrawContourHSV;
    private final MatOfPoint matOfPoint;
    private final Shape shape;
    private final DetectorType detectorType;

    public ObjectInfo(MatOfPoint matOfPoint, Shape shape, DetectorType detectorType, Scalar colorToDrawContourHSV) {
        this.colorToDrawContourHSV = colorToDrawContourHSV;
        this.matOfPoint = matOfPoint;
        this.shape = shape;
        this.detectorType = detectorType;
    }

    public Scalar getColorToDrawContourHSV() {
        return colorToDrawContourHSV;
    }

    public MatOfPoint getMatOfPoint() {
        return matOfPoint;
    }

    public Shape getShape() {
        return shape;
    }
}
