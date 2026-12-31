package org.firstinspires.ftc.teamcode.Mechanism;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;

/** Field bearing minus robot heading, using Pedro inches and CCW-positive radians. */
public final class TurretKinematics {
    // Nominal 20-inch opening and 12-inch cell depth. Use the horizontal
    // projection of the depth because this solver works in the Pedro XY plane.
    private static final double CELL_HALF_WIDTH_IN = 10.0;
    private static final double CELL_DEPTH_IN = 12.0 * Math.cos(Math.toRadians(30.0));
    // Keep the ball path away from either lip. This is the tuned corner clearance
    // from Red HIVE Shot Calibration.
    private static final double ENTRY_LIMIT_IN = CELL_HALF_WIDTH_IN - 4.5;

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
        double tx = cellX(blue, away);
        double ty = cellY(blue, away);
        if (!Double.isFinite(tx) || !Double.isFinite(ty)) {
            throw new IllegalArgumentException("Invalid turret target");
        }
        if (Math.abs(y - TurretConstants.FIELD_SPAN_IN / 2.0)
                <= TurretConstants.CENTER_Y_HOLD_HALF_WIDTH_IN) {
            return new Aim(tx, ty, tx, ty, 0.0, 0.0, away, true);
        }
        return solveFieldPoint(x, y, headingRad, tx, ty, away, vx, vy, omega, flightSeconds, true);
    }

    static Aim solveFieldPoint(Pose pose, double targetX, double targetY) {
        return solveFieldPoint(pose.x(), pose.y(), pose.heading(), targetX, targetY,
                targetY > TurretConstants.FIELD_SPAN_IN / 2.0, 0, 0, 0, 0, false);
    }

    private static Aim solveFieldPoint(double x, double y, double headingRad,
                                       double tx, double ty, boolean away,
                                       double vx, double vy, double omega, double flightSeconds,
                                       boolean selectWall) {
        // Rotate the robot-relative pivot offset into the field frame.
        double pivotX = x + Math.cos(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                - Math.sin(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotY = y + Math.sin(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                + Math.cos(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotVx = vx - omega * (pivotY - y);
        double pivotVy = vy + omega * (pivotX - x);
        if (selectWall) {
            // Audience and Away openings face opposite field ends. In cell-local
            // coordinates the opening is depth zero and the back wall is positive.
            double inwardY = away ? -1.0 : 1.0;
            // Select the wall from the effective release point. Subtracting the same
            // velocity lead below makes the ball's field path follow this sightline.
            double forwardGap = inwardY * (ty - (pivotY + pivotVy * flightSeconds));
            if (forwardGap > 0.0) {
                double shooterOffset = (pivotX + pivotVx * flightSeconds) - tx;
                // Where a direct ray to back-center crosses the opening. Clamp that
                // crossing to preserve lip clearance as the approach gets steeper.
                double centerCrossing = shooterOffset * CELL_DEPTH_IN / (forwardGap + CELL_DEPTH_IN);
                double entry = Math.max(-ENTRY_LIMIT_IN, Math.min(ENTRY_LIMIT_IN, centerCrossing));

                // Extend from the opening to the back plane. If the ray falls outside
                // the back wall, intersect the opposite side wall at a shallower depth.
                double lateralStep = entry - shooterOffset;
                double wallX = entry + lateralStep * CELL_DEPTH_IN / forwardGap;
                double wallDepth = CELL_DEPTH_IN;
                if (Math.abs(wallX) > CELL_HALF_WIDTH_IN) {
                    wallX = Math.copySign(CELL_HALF_WIDTH_IN, lateralStep);
                    wallDepth = forwardGap * (wallX - entry) / lateralStep;
                }
                tx += wallX;
                ty += inwardY * wallDepth;
            }
            // From behind the opening, keep the legacy opening-center bearing.
            // The existing center-zone forward hold is handled before this method.
        }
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
     * Distance to the original cell reference point. Shooter RPM and flight-time
     * calibration use this distance, so shifting the turret's aim does not change them.
     */
    public static double distanceToTarget(double x, double y, double headingRad, boolean blue) {
        boolean away = y > TurretConstants.FIELD_SPAN_IN / 2.0;
        double targetX = cellX(blue, away);
        double targetY = cellY(blue, away);
        double pivotX = x + Math.cos(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                - Math.sin(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        double pivotY = y + Math.sin(headingRad) * TurretConstants.PIVOT_FORWARD_IN
                + Math.cos(headingRad) * TurretConstants.PIVOT_LEFT_IN;
        return Math.hypot(targetX - pivotX, targetY - pivotY);
    }

    // The same field reference is used for wall aiming and the existing shot fit.
    private static double cellX(boolean blue, boolean away) {
        if (away) return blue ? TurretConstants.BLUE_SCORING_X_IN : TurretConstants.RED_SCORING_X_IN;
        return blue ? TurretConstants.BLUE_AUDIENCE_X_IN : TurretConstants.RED_AUDIENCE_X_IN;
    }

    private static double cellY(boolean blue, boolean away) {
        if (away) return blue ? TurretConstants.BLUE_SCORING_Y_IN : TurretConstants.RED_SCORING_Y_IN;
        return blue ? TurretConstants.BLUE_AUDIENCE_Y_IN : TurretConstants.RED_AUDIENCE_Y_IN;
    }

    public static double clampTicks(double ticks) {
        return Math.max(TurretConstants.MIN_TARGET_TICKS, Math.min(TurretConstants.MAX_TARGET_TICKS, ticks));
    }
}
