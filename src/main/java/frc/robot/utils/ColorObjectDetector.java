package frc.robot.utils;

import frc.robot.enums.DetectorType;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.List;

/** {@link ObjectDetector} that draws bounding boxes around every blob of its color. */
public class ColorObjectDetector extends ObjectDetector {

    /**
     * @param lowerColor lower HSV bound
     * @param upperColor upper HSV bound
     */
    public ColorObjectDetector(Scalar lowerColor, Scalar upperColor, DetectorType detectorType) {
        super(lowerColor, upperColor, detectorType);
    }

    /**
     * Detects and draws a bounding box around every object of the configured color.
     *
     * @param frame input frame
     * @return the frame with rectangles drawn around all detected objects
     */
    public Mat detectObject(Mat frame, Scalar colorBGR) {
        List<ObjectInfo> objectInfos = new ArrayList<>();
        try {
            objectInfos = findContours(frame, colorBGR, detectorType);
        } catch (IndexOutOfBoundsException ignored) {
        }
        // Collect the center of every detected object.
        List<Point> centers = new ArrayList<>();
        for (ObjectInfo objectInfo : objectInfos) {
            Rect boundingRect = Imgproc.boundingRect(objectInfo.getMatOfPoint());
            Imgproc.rectangle(frame,
                    new Point(boundingRect.x, boundingRect.y),
                    new Point(boundingRect.x + boundingRect.width, boundingRect.y + boundingRect.height),
                    objectInfo.getColorToDrawContourHSV(),
                    2);
            centers.add(new Point(boundingRect.x + boundingRect.width / 2.0,
                    boundingRect.y + boundingRect.height / 2.0));
        }
        this.lastCenterPoints = centers;
        return frame;
    }
}
