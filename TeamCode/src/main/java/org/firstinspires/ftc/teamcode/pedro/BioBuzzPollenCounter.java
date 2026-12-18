package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.config.Config;

import java.util.concurrent.TimeUnit;

/** Detects a full hopper from the color sensor's hue. */
@Config
public final class BioBuzzPollenCounter {
    // HSV hue in degrees, based on the observed reading with four balls loaded.
    public static double FULL_HUE_MIN = 55;
    public static double FULL_HUE_MAX = 60;

    private static final long SETTLE_NANOS = TimeUnit.MILLISECONDS.toNanos(100);
    private float hue;
    private boolean fullReading;
    private boolean full;
    private long fullSince;

    void update(float hue) {
        this.hue = hue;
        long now = System.nanoTime();
        boolean inRange = hue >= FULL_HUE_MIN && hue <= FULL_HUE_MAX;
        if (inRange && !fullReading) {
            fullSince = now;
        }
        fullReading = inRange;
        full = fullReading && now - fullSince >= SETTLE_NANOS;
    }

    float getHue() {
        return hue;
    }

    boolean hasFullReading() {
        return fullReading;
    }

    boolean isFull() {
        return full;
    }
}
