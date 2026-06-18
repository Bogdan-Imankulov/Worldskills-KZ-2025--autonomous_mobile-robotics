package frc.robot.utils;

import frc.robot.RobotContainer;

import java.util.Arrays;

/** Small geometry helpers used to estimate the robot's heading error from side distances. */
public class GeometryUtils {

    /**
     * Computes the angles of quadrilateral ABCD where AB is the base and AD, BC are
     * the two sides perpendicular to it.
     *
     * @param sideAB length of base AB
     * @param sideAD length of side AD (perpendicular to AB)
     * @param sideBC length of side BC (perpendicular to AB)
     * @return angles [angleA, angleB, angleC, angleD] in degrees
     */
    private static double[] calculateAngles(double sideAB, double sideAD, double sideBC) {
        // Vertex coordinates (A at the origin).
        double ax = 0, ay = 0;           // A
        double dx = 0, dy = sideAD;      // D
        double bx = sideAB, by = 0;      // B
        double cx = sideAB, cy = sideBC; // C

        double angleA = 90.0; // by construction
        double angleB = 90.0; // by construction
        double angleC = calculateAngleAtVertex(bx, by, cx, cy, dx, dy);
        double angleD = calculateAngleAtVertex(ax, ay, dx, dy, cx, cy);

        return new double[]{angleA, angleB, angleC, angleD};
    }

    /**
     * Computes the angle at vertex P2 between vectors P2->P1 and P2->P3.
     */
    private static double calculateAngleAtVertex(double x1, double y1,
                                                 double x2, double y2,
                                                 double x3, double y3) {
        double v1x = x1 - x2;
        double v1y = y1 - y2;
        double v2x = x3 - x2;
        double v2y = y3 - y2;

        double dotProduct = v1x * v2x + v1y * v2y;
        double len1 = Math.sqrt(v1x * v1x + v1y * v1y);
        double len2 = Math.sqrt(v2x * v2x + v2y * v2y);

        double cosAngle = dotProduct / (len1 * len2);
        cosAngle = Math.max(-1.0, Math.min(1.0, cosAngle)); // guard against rounding errors

        return Math.toDegrees(Math.acos(cosAngle));
    }

    /**
     * Returns the heading error (degrees) derived from two side distances and the base width.
     */
    public static double calculateSideAngle(double ab, double ad, double bc) {
        ab = Math.round(ab);
        ad = Math.round(ad);
        bc = Math.round(bc);
        double[] angles = calculateAngles(ab, ad, bc);
        angles = Arrays.stream(angles).map(RobotContainer::round2).toArray();
        return 90 - angles[3];
    }
}
