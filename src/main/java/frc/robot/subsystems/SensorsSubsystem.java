package frc.robot.subsystems;

import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.Ultrasonic;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.ArrayDeque;
import java.util.Comparator;
import java.util.List;
import java.util.stream.Collectors;
import static frc.robot.Constants.*;

public class SensorsSubsystem extends SubsystemBase {
    // Smaller cache for ultrasonics so median follows motion faster
    private final Ultrasonic frontSonic;
    private final AnalogInput frontSharp;
    private final Ultrasonic backSonic;
    private final AnalogInput backSharp;
    private final ArrayDeque<Double> frontSonicCache = new ArrayDeque<>(SONIC_CACHE_SIZE);
    private final ArrayDeque<Double> backSonicCache = new ArrayDeque<>(SONIC_CACHE_SIZE);
    private final ArrayDeque<Double> frontSharpCache = new ArrayDeque<>(SHARP_CACHE_SIZE);
    private final ArrayDeque<Double> backSharpCache = new ArrayDeque<>(SHARP_CACHE_SIZE);

    // States for filtering
    private static final class FilterState {
        double lastFiltered = 0.0;
        double lastNormal = 0.0;
    }

    private final FilterState frontSonicState = new FilterState();
    private final FilterState backSonicState = new FilterState();
    private final FilterState frontSharpState = new FilterState();
    private final FilterState backSharpState = new FilterState();

    public SensorsSubsystem() {
        frontSonic = new Ultrasonic(FRONT_SONIC_PING, FRONT_SONIC_ECHO, Ultrasonic.Unit.kMillimeters);
        frontSharp = new AnalogInput(FRONT_SHARP_PORT);
        backSonic = new Ultrasonic(BACK_SONIC_PING, BACK_SONIC_ECHO, Ultrasonic.Unit.kMillimeters);
        backSharp = new AnalogInput(BACK_SHARP_PORT);
        // Enable automatic mode for both ultrasonic sensors to handle pinging automatically
        frontSonic.setAutomaticMode(true);
        backSonic.setAutomaticMode(true);
    }

    // Generic filter logic extracted from getSecondSonicDistance and reused for all sensors
    private double filterNormalize(ArrayDeque<Double> cache, FilterState state, double raw, String label) {
        double EMA_COEF = EMA_COEF_SONIC;
        if (label.toLowerCase().contains("sharp")) {
            EMA_COEF = EMA_COEF_SHARP;

        }
        // Prepare sorted window for robust statistics
        List<Double> sorted = cache.stream()
                .filter(v -> v != null && v > 0.0)
                .sorted(Comparator.comparingDouble(Double::doubleValue))
                .collect(Collectors.toList());
        int n = sorted.size();
        if (n == 0) {
            return raw;
        }

        // Median
        double median = sorted.get(n / 2);

        // Interquartile range (IQR) as noise estimate, with bounds for small n
        double iqr = 0.0;
        if (n >= 4) {
            double q1 = sorted.get(n / 4);
            double q3 = sorted.get((3 * n) / 4);
            iqr = q3 - q1;
        }

        // Adaptive max delta (stricter when noise grows)
        // IQR=0 => 10; IQR=80 => 8
        double adaptiveMaxDelta = 10.0 - Math.min(2.0, iqr / 40.0);

        // Rate limit changes instead of outright rejecting large steps
        double prev = state.lastFiltered;
        double target = median;
        double filtered;
        if (prev == 0.0) {
            filtered = target;
        } else {
            // Allow up to MAX_STEP_MM per update; also allow slightly larger steps when noise is low
            final double MAX_STEP_MM = 60.0; // per update step limit
            double allow = Math.max(MAX_STEP_MM, adaptiveMaxDelta * 4.0);
            double delta = target - prev;
            if (Math.abs(delta) <= allow) {
                filtered = target;
            } else {
                filtered = prev + Math.copySign(allow, delta);
            }
        }
        state.lastFiltered = filtered;

        // Weak EMA smoothing
        if (state.lastNormal == 0.0) {
            state.lastNormal = filtered;
        } else {
            state.lastNormal = EMA_COEF * filtered + (1 - EMA_COEF) * state.lastNormal;
        }

        return state.lastNormal;
    }

    private void pushCache(ArrayDeque<Double> cache, int maxSize, double value) {
        if (value > 0) {
            if (cache.size() == maxSize) {
                cache.removeLast();
            }
            cache.addFirst(value);
        }
    }

    // RAW getters update cache
    private double getFrontSonicRawDistance() {
        double range = frontSonic.isRangeValid() ? frontSonic.getRangeMM() : 0.0;
        if (range <= 0 && !frontSonicCache.isEmpty()) {
            range = frontSonicCache.peekFirst();
        }
        pushCache(frontSonicCache, SONIC_CACHE_SIZE, range);
        return range;
    }

    private double getBackSonicRawDistance() {
        double range = backSonic.isRangeValid() ? backSonic.getRangeMM() : 0.0;
        if (range <= 0 && !backSonicCache.isEmpty()) {
            range = backSonicCache.peekFirst();
        }
        pushCache(backSonicCache, SONIC_CACHE_SIZE, range);
        return range;
    }

    private double getFrontSharpRawDistance() {
        double dist = (((Math.pow(frontSharp.getAverageVoltage(), -1.2045)) * 27.726) + 1) * 10;
        if (dist <= 0 && !frontSharpCache.isEmpty()) {
            dist = frontSharpCache.peekFirst();
        }
        pushCache(frontSharpCache, SHARP_CACHE_SIZE, dist);
        return dist;
    }

    private double getBackSharpRawDistance() {
        double dist = ((Math.pow(backSharp.getAverageVoltage(), -1.2045)) * 27.726 + 1) * 10;
        if (dist <= 0 && !backSharpCache.isEmpty()) {
            dist = backSharpCache.peekFirst();
        }
        pushCache(backSharpCache, SHARP_CACHE_SIZE, dist);
        return dist;
    }

    // Filtered getters use the shared logic
    public double getFrontSharpDistance() {
        return filterNormalize(frontSharpCache, frontSharpState, getFrontSharpRawDistance(), "frontSharp");
    }

    public double getBackSharpDistance() {
        return filterNormalize(backSharpCache, backSharpState, getBackSharpRawDistance(), "backSharp");
    }

    public double getFrontSonicDistance() {
        return filterNormalize(frontSonicCache, frontSonicState, getFrontSonicRawDistance(), "frontSonic");
    }

    public double getBackSonicDistance() {
        return filterNormalize(backSonicCache, backSonicState, getBackSonicRawDistance(), "backSonic");
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        // Live distances for the dashboard (rounded to 2 decimals).
        builder.addDoubleProperty("back Sonic", () -> frc.robot.RobotContainer.round2(getBackSonicDistance()), null);
        builder.addDoubleProperty("back Sharp", () -> frc.robot.RobotContainer.round2(getBackSharpDistance()), null);
        builder.addDoubleProperty("front Sonic", () -> frc.robot.RobotContainer.round2(getFrontSonicDistance()), null);
        builder.addDoubleProperty("front Sharp", () -> frc.robot.RobotContainer.round2(getFrontSharpDistance()), null);
    }
}
