package org.firstinspires.ftc.teamcode.util;

import java.util.List;

/** Ordinary least squares fit of y = slope * x + intercept. */
public final class LinearRegression {
    public final double slope;
    public final double intercept;
    /** Coefficient of determination; 1.0 is a perfect line. NaN if all y values are equal. */
    public final double rSquared;
    public final int count;

    private LinearRegression(double slope, double intercept, double rSquared, int count) {
        this.slope = slope;
        this.intercept = intercept;
        this.rSquared = rSquared;
        this.count = count;
    }

    public double predict(double x) {
        return slope * x + intercept;
    }

    /**
     * Fits the points (xs[i], ys[i]).
     *
     * @throws IllegalArgumentException with a readable reason when a fit is not possible
     */
    public static LinearRegression fit(List<Double> xs, List<Double> ys) {
        int n = xs.size();
        if (n != ys.size()) {
            throw new IllegalArgumentException("x and y lists differ in length");
        }
        if (n < 2) {
            throw new IllegalArgumentException("Need at least 2 samples, have " + n);
        }
        double meanX = 0, meanY = 0;
        for (int i = 0; i < n; i++) {
            meanX += xs.get(i);
            meanY += ys.get(i);
        }
        meanX /= n;
        meanY /= n;

        double sxx = 0, sxy = 0, syy = 0;
        for (int i = 0; i < n; i++) {
            double dx = xs.get(i) - meanX;
            double dy = ys.get(i) - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx < 1e-12) {
            throw new IllegalArgumentException("All distances are the same, so no line can be fit");
        }
        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;
        double rSquared = syy < 1e-12 ? Double.NaN : (sxy * sxy) / (sxx * syy);
        return new LinearRegression(slope, intercept, rSquared, n);
    }
}
