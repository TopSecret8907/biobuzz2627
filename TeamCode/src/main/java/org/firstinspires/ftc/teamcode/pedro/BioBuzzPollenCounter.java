package org.firstinspires.ftc.teamcode.pedro;

import java.util.concurrent.TimeUnit;

/** Detects a full hopper from the color sensor's hue. */
final class BioBuzzPollenCounter {
    private static final long SETTLE_NANOS = TimeUnit.MILLISECONDS.toNanos(100);
    private float hue;
    private boolean fullReading;
    private boolean full;
    private long fullSince;

    void update(float hue, double minFullHue, double maxFullHue) {
        this.hue = hue;
        long now = System.nanoTime();
        boolean inRange = hue >= minFullHue && hue <= maxFullHue;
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
