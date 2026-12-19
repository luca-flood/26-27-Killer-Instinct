package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Holds the latest autonomous field pose for the next TeleOp in this Robot Controller process. */
public final class AutonomousPose {
    private static Pose pendingPose;
    private static boolean pendingBlueAlliance;

    private AutonomousPose() {}

    public static synchronized void save(Pose pose, boolean blueAlliance) {
        // A pose at the exact field corner means odometry never reported a position, not that
        // the robot is there. Keep the last good pose (or none) so teleop uses its default.
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || Math.hypot(pose.x(), pose.y()) < 0.5) {
            return;
        }
        pendingPose = new Pose(pose.x(), pose.y(), pose.heading());
        pendingBlueAlliance = blueAlliance;
    }

    public static synchronized Pose take(boolean blueAlliance) {
        Pose pose = pendingBlueAlliance == blueAlliance ? pendingPose : null;
        pendingPose = null;
        return pose;
    }

    public static synchronized void clear() {
        pendingPose = null;
    }
}
