package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;

/**
 * The line saved by the Shooter Regression OpModes: flywheel speed = slope * distance + intercept.
 * Distance is in inches and speed in ticks per second.
 */
public final class ShooterFit {
    public static final String FILE_NAME = "shooter_regression_fit.txt";

    /**
     * Safety limits on a predicted speed. A line extrapolated far outside the distances it was
     * collected at can ask for a speed the flywheel should never see. Adjust to your shooter.
     */
    public static final double MIN_TICKS_PER_SEC = 800;
    public static final double MAX_TICKS_PER_SEC = 2000;

    public final double slope;
    public final double intercept;
    public final double rSquared;
    public final int samples;

    private ShooterFit(double slope, double intercept, double rSquared, int samples) {
        this.slope = slope;
        this.intercept = intercept;
        this.rSquared = rSquared;
        this.samples = samples;
    }

    /** The line's speed for this distance, with no limits applied. */
    public double rawSpeedAt(double distanceIn) {
        return slope * distanceIn + intercept;
    }

    /** The line's speed for this distance, limited to the safe range. NaN if the line gives NaN. */
    public double speedAt(double distanceIn) {
        double speed = rawSpeedAt(distanceIn);
        if (!Double.isFinite(speed)) return Double.NaN;
        return Math.max(MIN_TICKS_PER_SEC, Math.min(MAX_TICKS_PER_SEC, speed));
    }

    /** Loads the fit from the Robot Controller's settings folder; null if it has not been saved yet. */
    public static ShooterFit loadSaved() throws IOException {
        return load(AppUtil.getInstance().getSettingsFile(FILE_NAME));
    }

    /**
     * Reads slope, intercept, r_squared and samples.
     *
     * @return null when the file does not exist
     * @throws IllegalArgumentException if the file has no usable slope and intercept
     */
    public static ShooterFit load(File file) throws IOException {
        if (!file.exists()) return null;
        double slope = Double.NaN, intercept = Double.NaN, rSquared = Double.NaN;
        int samples = 0;
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = reader.readLine()) != null) {
                String[] parts = line.trim().split("=");
                if (parts.length != 2) continue;
                String value = parts[1].trim();
                switch (parts[0].trim()) {
                    case "slope": slope = Double.parseDouble(value); break;
                    case "intercept": intercept = Double.parseDouble(value); break;
                    case "r_squared": rSquared = Double.parseDouble(value); break;
                    case "samples": samples = Integer.parseInt(value); break;
                    default: break;
                }
            }
        }
        if (!Double.isFinite(slope) || !Double.isFinite(intercept)) {
            throw new IllegalArgumentException("fit file is missing a slope or intercept");
        }
        return new ShooterFit(slope, intercept, rSquared, samples);
    }
}
