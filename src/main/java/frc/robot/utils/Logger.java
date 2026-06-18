package frc.robot.utils;

import edu.wpi.first.wpilibj.Timer;

/**
 * Minimal console logger with simple time-based throttling so that high-rate
 * loops do not flood stdout. {@link #immediateLog(String)} bypasses throttling.
 */
public class Logger {

    private static final Timer timer = new Timer();
    private static final double INTERVAL = 0.5;

    static {
        timer.start();
    }

    /** @return true at most once per {@code interval} seconds. */
    public static boolean shouldLog(double interval) {
        if (timer.hasElapsed(interval)) {
            timer.reset();
            return true;
        }
        return false;
    }

    /** Logs at most once per {@link #INTERVAL} seconds. */
    public static void log(String message) {
        if (shouldLog(INTERVAL)) {
            System.out.println(message);
        }
    }

    /** Logs at most once every 2 seconds. */
    public static void longDelayedLog(String message) {
        if (shouldLog(2)) {
            System.out.println(message);
        }
    }

    /** Logs unconditionally. */
    public static void immediateLog(String message) {
        System.out.println(message);
    }
}
