package org.firstinspires.ftc.teamcode.opmode.test;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.Limelight;

import java.util.function.Consumer;

/**
 * Keeps an OpMode's odometry start position set to the Limelight's hive-corrected pose while
 * INIT runs. Call {@link #poll()} from disabledPeriodic().
 *
 * The framework only polls the Limelight once an OpMode is running, so this polls it by hand
 * during INIT. The pose is only replaced when the hive solver gives a valid one; otherwise the
 * OpMode's own default start position stays in place.
 */
final class LimelightStartSeeder {
    private final Limelight limelight;
    private final Consumer<Pose> applyPose;
    private String source;
    private String status = "Waiting for Limelight";

    /**
     * @param defaultSource text shown as the start position source until a valid reading arrives
     * @param applyPose     called with each valid Limelight pose, e.g. setOdometryPose
     */
    LimelightStartSeeder(KillerInstinctRobot robot, HardwareMap hardwareMap, boolean blueAlliance,
                         String defaultSource, Consumer<Pose> applyPose) {
        this.limelight = robot.limelight;
        this.source = defaultSource;
        this.applyPose = applyPose;
        // Same pipelines AllianceAuto uses. Started now so there are frames during INIT.
        limelight.configure(hardwareMap, blueAlliance ? 3 : 4);
        limelight.start();
    }

    void poll() {
        limelight.periodic();
        limelight.readPose(this::apply).start();
    }

    private void apply(Limelight.PoseReading reading) {
        status = reading.status;
        Pose pose = reading.pose;
        if (pose == null) return;
        applyPose.accept(pose);
        source = String.format("Limelight  X %.1f  Y %.1f  H %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /** Where the current start position came from. */
    String source() {
        return source;
    }

    /** The Limelight's latest pose status, e.g. "OK" or the reason a correction failed. */
    String status() {
        return status;
    }

    void close() {
        limelight.close();
    }
}
