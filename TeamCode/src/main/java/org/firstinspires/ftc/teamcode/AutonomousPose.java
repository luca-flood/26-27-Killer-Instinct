package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Mechanism.Turret;

/** One-use handoff to the next TeleOp in this Robot Controller process. */
public final class AutonomousPose {
    private static AutonomousPose pending;

    private final boolean blueAlliance;
    /** Last valid field pose, or null if odometry never reported one. */
    public final Pose pose;
    /** Clockwise from robot forward, including the encoder offset, or null if unavailable. */
    public final Double turretClockwiseDeg;

    private AutonomousPose(Pose pose, boolean blueAlliance, Double turretClockwiseDeg) {
        this.pose = pose;
        this.blueAlliance = blueAlliance;
        this.turretClockwiseDeg = turretClockwiseDeg;
    }

    public static synchronized void save(Pose pose, boolean blueAlliance, double turretClockwiseDeg) {
        AutonomousPose last = pending != null && pending.blueAlliance == blueAlliance ? pending : null;
        // A missing or (0,0) odometry reading must not discard a newer turret measurement.
        Pose fieldPose = last == null ? null : last.pose;
        if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading()) && Math.hypot(pose.x(), pose.y()) >= 0.5) {
            fieldPose = new Pose(pose.x(), pose.y(), pose.heading());
        }
        Double angle = last == null ? null : last.turretClockwiseDeg;
        if (Turret.canInitializeAt(turretClockwiseDeg)) angle = turretClockwiseDeg;
        pending = fieldPose == null && angle == null ? null : new AutonomousPose(fieldPose, blueAlliance, angle);
    }

    public static synchronized AutonomousPose take(boolean blueAlliance) {
        AutonomousPose saved = pending;
        pending = null;
        return saved != null && saved.blueAlliance == blueAlliance ? saved : null;
    }

    public static synchronized void clear() {
        pending = null;
    }
}
