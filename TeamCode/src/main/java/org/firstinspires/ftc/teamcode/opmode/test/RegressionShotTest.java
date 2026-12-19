package org.firstinspires.ftc.teamcode.opmode.test;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.RobotConstants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.opmode.TeleOp.fullTestNextFTC;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;

/**
 * Teleop that sets the flywheel speed from the distance to the goal, using the line saved by the
 * Shooter Regression OpModes (speed = slope * distance + intercept).
 *
 * It is the normal teleop with one change: the right trigger and the A-button autoshoot use the
 * predicted speed for the current distance instead of a fixed number. While the right trigger is
 * held, the speed follows the distance as you drive.
 *
 * The fit is read from /sdcard/FIRST/settings/shooter_regression_fit.txt when the OpMode is
 * initialized. Without that file, or without a robot pose, it falls back to the normal fixed
 * speeds, and telemetry says so.
 */
public abstract class RegressionShotTest extends fullTestNextFTC {
    private static final String FIT_FILE = "shooter_regression_fit.txt";
    /**
     * Safety limits on the predicted speed. A fit extrapolated far outside the distances it was
     * collected at can ask for a speed the flywheel should never see. Adjust to your shooter.
     */
    private static final double MIN_TICKS_PER_SEC = 800;
    private static final double MAX_TICKS_PER_SEC = 2000;
    /** Re-command the flywheel while the trigger is held only when the target moves this much. */
    private static final double RECOMMAND_THRESHOLD_TICKS_PER_SEC = 10;

    /** A saved line: speed = slope * distance + intercept. */
    private static final class Fit {
        final double slope;
        final double intercept;
        final double rSquared;
        final int samples;

        Fit(double slope, double intercept, double rSquared, int samples) {
            this.slope = slope;
            this.intercept = intercept;
            this.rSquared = rSquared;
            this.samples = samples;
        }
    }

    private final KillerInstinctRobot robot;
    private final LimelightStartSeeder startSeeder;
    private final File fitFile;
    private final Fit fit;
    private final String fitProblem;
    private double lastCommandedTicksPerSec = Double.NaN;

    protected RegressionShotTest(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot, blueAlliance);
        this.robot = robot;
        setOdometryPose(new Pose(
                TurretConstants.REGRESSION_START_X_IN,
                TurretConstants.REGRESSION_START_Y_IN,
                Math.toRadians(blueAlliance ? TurretConstants.BLUE_START_HEADING_DEG
                        : TurretConstants.START_HEADING_DEG)));
        startSeeder = new LimelightStartSeeder(robot, hardwareMap, blueAlliance,
                "Regression default (field center)", this::setOdometryPose);
        fitFile = AppUtil.getInstance().getSettingsFile(FIT_FILE);

        Fit loaded = null;
        String problem = "";
        try {
            loaded = readFit(fitFile);
            if (loaded == null) problem = "No fit file yet. Run a Shooter Regression OpMode first.";
        } catch (IOException | RuntimeException exception) {
            problem = "Could not read fit: " + exception.getMessage();
        }
        fit = loaded;
        fitProblem = problem;
    }

    @Override
    protected double shootTicksPerSec() {
        return predictedTicksPerSec();
    }

    @Override
    protected double autoshootTicksPerSec() {
        return predictedTicksPerSec();
    }

    @Override
    protected boolean verboseTelemetry() {
        return false;
    }

    @Override
    public void disabledPeriodic() {
        startSeeder.poll();
        showShotTelemetry();
        telemetry.addData("Start position from", startSeeder.source());
        telemetry.addData("Limelight status", startSeeder.status());
        super.disabledPeriodic();
    }

    @Override
    public void periodic() {
        followDistanceWhileShooting();
        showShotTelemetry();
        super.periodic();
    }

    @Override
    public void end() {
        startSeeder.close();
        super.end();
    }

    /** While the right trigger is held, keep the flywheel on the speed for the current distance. */
    private void followDistanceWhileShooting() {
        if (gamepad1.right_trigger <= TeleOpConstants.TRIGGER_THRESHOLD) {
            lastCommandedTicksPerSec = Double.NaN;
            return;
        }
        double target = predictedTicksPerSec();
        if (Double.isNaN(lastCommandedTicksPerSec)
                || Math.abs(target - lastCommandedTicksPerSec) >= RECOMMAND_THRESHOLD_TICKS_PER_SEC) {
            lastCommandedTicksPerSec = target;
            robot.shooter.setVelocityTicksPerSecond(target).schedule();
        }
    }

    private void showShotTelemetry() {
        if (fit == null) {
            telemetry.addData("Equation", "none, using fixed speed");
            telemetry.addData("Fit file", fitProblem);
        } else {
            telemetry.addData("Equation", String.format("speed = %.3f * dist + %.2f", fit.slope, fit.intercept));
            telemetry.addData("Fit quality", String.format("R^2 %.3f from %d points", fit.rSquared, fit.samples));
        }
        double distance = currentDistanceIn();
        telemetry.addData("Distance to goal",
                Double.isNaN(distance) ? "no pose" : String.format("%.1f in", distance));
        telemetry.addData("Shot speed", describePrediction(distance));
        telemetry.addData("Measured speed", "%.0f ticks/s", robot.shooter.getRightVelocityTicksPerSecond());
    }

    private String describePrediction(double distance) {
        if (fit == null) return String.format("%.0f ticks/s (fixed)", TeleOpConstants.SHOOT_TICKS_PER_SEC);
        if (Double.isNaN(distance)) return String.format("%.0f ticks/s (fixed, no pose)", TeleOpConstants.SHOOT_TICKS_PER_SEC);
        double raw = fit.slope * distance + fit.intercept;
        double used = predictedTicksPerSec();
        return raw == used
                ? String.format("%.0f ticks/s", used)
                : String.format("%.0f ticks/s (limited from %.0f)", used, raw);
    }

    /** Speed for the current distance, limited to a safe range; the fixed teleop speed as a fallback. */
    private double predictedTicksPerSec() {
        double distance = currentDistanceIn();
        if (fit == null || Double.isNaN(distance)) return TeleOpConstants.SHOOT_TICKS_PER_SEC;
        double speed = fit.slope * distance + fit.intercept;
        if (!Double.isFinite(speed)) return TeleOpConstants.SHOOT_TICKS_PER_SEC;
        return Math.max(MIN_TICKS_PER_SEC, Math.min(MAX_TICKS_PER_SEC, speed));
    }

    /** Distance from the turret pivot to the goal for the current pose, or NaN without a pose. */
    private double currentDistanceIn() {
        Pose pose = robotPose();
        if (pose == null) return Double.NaN;
        return TurretKinematics.distanceToTarget(pose.x(), pose.y(), pose.heading(), isBlueAlliance());
    }

    /** Reads slope, intercept, r_squared and samples; returns null when the file does not exist. */
    private static Fit readFit(File file) throws IOException {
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
        return new Fit(slope, intercept, rSquared, samples);
    }
}
