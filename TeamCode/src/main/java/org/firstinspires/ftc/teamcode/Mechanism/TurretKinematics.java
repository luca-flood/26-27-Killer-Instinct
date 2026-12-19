package org.firstinspires.ftc.teamcode.Mechanism;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;

/** Field bearing minus robot heading, using Pedro inches and CCW-positive radians. */
public final class TurretKinematics {
    private TurretKinematics() {}

    public static final class Aim {
        public final double targetX, targetY, requestedRad, limitedRad;
        public final double aimX, aimY;
        public final boolean away, reachable;
        public final boolean centerZone;

        private Aim(double targetX, double targetY, double aimX, double aimY,
                    double requestedRad, double limitedRad, boolean away, boolean centerZone) {
            this.targetX = targetX;
            this.targetY = targetY;
            this.aimX = aimX;
            this.aimY = aimY;
            this.requestedRad = requestedRad;
            this.limitedRad = limitedRad;
            this.away = away;
            this.centerZone = centerZone;
            this.reachable = Math.abs(requestedRad - limitedRad) < 1e-9;
        }
    }

    public static Aim solve(double x, double y, double headingRad, boolean blue) {
        return solveMoving(x, y, headingRad, blue, 0, 0, 0, 0);
    }

    /** Constant-velocity flight model; velocity is field-relative inches/s, omega radians/s. */
    public static Aim solveMoving(double x, double y, double headingRad, boolean blue,
                                  double vx, double vy, double omega, double flightSeconds) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingRad)) {
            throw new IllegalArgumentException("Invalid robot pose");
        }
        if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega)
                || !Double.isFinite(flightSeconds) || flightSeconds < 0 || flightSeconds > 2) {
            throw new IllegalArgumentException("Invalid velocity or flight time (expected 0-2 seconds)");
        }
        boolean away = y > TurretConstants.FIELD_SPAN_IN / 2.0;
        double tx, ty;
        if (away) {
            tx = blue ? TurretConstants.BLUE_SCORING_X_IN : TurretConstants.RED_SCORING_X_IN;
            ty = blue ? TurretConstants.BLUE_SCORING_Y_IN : TurretConstants.RED_SCORING_Y_IN;
        } else {
            tx = blue ? TurretConstants.BLUE_AUDIENCE_X_IN : TurretConstants.RED_AUDIENCE_X_IN;
            ty = blue ? TurretConstants.BLUE_AUDIENCE_Y_IN : TurretConstants.RED_AUDIENCE_Y_IN;
        }
        if (!Double.isFinite(tx) || !Double.isFinite(ty)) {
            throw new IllegalArgumentException("Invalid turret target");
        }
        if (Math.abs(y - TurretConstants.FIELD_SPAN_IN / 2.0)
                <= TurretConstants.CENTER_Y_HOLD_HALF_WIDTH_IN) {
            return new Aim(tx, ty, tx, ty, 0.0, 0.0, away, true);
        }
        return solveFieldPoint(x, y, headingRad, tx, ty, away, vx, vy, omega, flightSeconds);
    }

    static Aim solveFieldPoint(Pose pose, double targetX, double targetY) {
        return solveFieldPoint(pose.x(), pose.y(), pose.heading(), targetX, targetY,
                targetY > TurretConstants.FIELD_SPAN_IN / 2.0, 0, 0, 0, 0);
    }

    private static Aim solveFieldPoint(double x, double y, double headingRad,
                                       double tx, double ty, boolean away,
                                       double vx, double vy, double omega, double flightSeconds) {
        // Rotate the robot-relative pivot offset into the field frame.
        double pivotX = x + Math.cos(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                - Math.sin(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotY = y + Math.sin(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                + Math.cos(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotVx = vx - omega * (pivotY - y);
        double pivotVy = vy + omega * (pivotX - x);
        // The projectile inherits release-point velocity; aim against that inherited motion.
        double aimX = tx - pivotVx * flightSeconds;
        double aimY = ty - pivotVy * flightSeconds;
        if (Math.hypot(aimX - pivotX, aimY - pivotY) < 1e-6) {
            throw new IllegalArgumentException("Target coincides with turret pivot");
        }
        double angle = Math.atan2(aimY - pivotY, aimX - pivotX) - headingRad;
        angle = Math.atan2(Math.sin(angle), Math.cos(angle));
        double ticks = angle * TurretConstants.TICKS_PER_REV / (2.0 * Math.PI)
                * TurretConstants.ENCODER_TICKS_PER_CCW_TICK;
        double limitedTicks = clampTicks(ticks);
        double limitedAngle = limitedTicks * (2.0 * Math.PI) / TurretConstants.TICKS_PER_REV
                / TurretConstants.ENCODER_TICKS_PER_CCW_TICK;
        return new Aim(tx, ty, aimX, aimY, angle, limitedAngle, away, false);
    }

    /**
     * Distance in inches from the turret pivot to the goal the turret aims at for this pose.
     * Uses the same target choice as {@link #solve}, so it matches what the turret tracks.
     */
    public static double distanceToTarget(double x, double y, double headingRad, boolean blue) {
        Aim aim = solve(x, y, headingRad, blue);
        double pivotX = x + Math.cos(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                - Math.sin(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotY = y + Math.sin(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                + Math.cos(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        return Math.hypot(aim.targetX - pivotX, aim.targetY - pivotY);
    }

    public static double clampTicks(double ticks) {
        return Math.max(TurretConstants.MIN_TARGET_TICKS, Math.min(TurretConstants.MAX_TARGET_TICKS, ticks));
    }
}
