package org.firstinspires.ftc.teamcode.opmode.test;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.Limelight;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.RobotConstants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.opmode.TeleOp.fullTestNextFTC;
import org.firstinspires.ftc.teamcode.util.LinearRegression;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import dev.nextftc.robot.triggers.CommandGamepad;

/**
 * Collects shooter data and fits a line: flywheel speed as a function of distance to the goal.
 *
 * It is the normal teleop plus a recorder, with only the regression telemetry on screen.
 * Drive to a spot, use dpad up/down to change the flywheel speed until shots land, hold the
 * right trigger to spin up, then press X to log the sample. The equation updates after every
 * change, so there is no separate "run" step.
 *
 *   X          record a sample (distance, target speed, measured speed) to the CSV file
 *   Dpad up    target speed + step
 *   Dpad down  target speed - step
 *   Dpad left  delete the last recorded sample
 *
 * Samples already in the file are loaded at INIT, so runs accumulate. Files are in
 * /sdcard/FIRST/settings on the Robot Controller phone.
 */
public abstract class ShooterRegression extends fullTestNextFTC {
    private static final String SAMPLES_FILE = "shooter_regression.csv";
    private static final String FIT_FILE = "shooter_regression_fit.txt";
    private static final String CSV_HEADER = "distance_in,target_ticks_per_sec,measured_ticks_per_sec";
    private static final double VELOCITY_STEP_TICKS_PER_SEC = 20;

    private final KillerInstinctRobot robot;
    private final File samplesFile;
    private final File fitFile;
    /** Each entry is {distance_in, target_ticks_per_sec, measured_ticks_per_sec}. */
    private final List<double[]> samples = new ArrayList<>();
    private double targetTicksPerSec = TeleOpConstants.SHOOT_TICKS_PER_SEC;
    private String equation = "";
    private String fitQuality = "";
    private String message = "Ready";
    private String startPoseSource = "Regression default (field center)";
    private String limelightStatus = "Waiting for Limelight";

    protected ShooterRegression(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot, blueAlliance);
        this.robot = robot;
        // Default start for regression testing; a valid Limelight pose replaces it during INIT.
        setOdometryPose(new Pose(
                TurretConstants.REGRESSION_START_X_IN,
                TurretConstants.REGRESSION_START_Y_IN,
                Math.toRadians(blueAlliance ? TurretConstants.BLUE_START_HEADING_DEG
                        : TurretConstants.START_HEADING_DEG)));
        // Same pipelines AllianceAuto uses. Started now so there are frames during INIT.
        robot.limelight.configure(hardwareMap, blueAlliance ? 3 : 4);
        robot.limelight.start();
        samplesFile = AppUtil.getInstance().getSettingsFile(SAMPLES_FILE);
        fitFile = AppUtil.getInstance().getSettingsFile(FIT_FILE);
        try {
            samples.addAll(readSamples());
        } catch (IOException exception) {
            message = "Could not read saved samples: " + exception.getMessage();
        }
        refit();
    }

    @Override
    protected double shootTicksPerSec() {
        return targetTicksPerSec;
    }

    /** This OpMode shows its own telemetry, so hide the normal teleop readouts. */
    @Override
    protected boolean verboseTelemetry() {
        return false;
    }

    /**
     * During INIT, keep the odometry pose set to the Limelight's hive-corrected pose whenever
     * it has a valid one. Once the match starts the odometry takes over on its own.
     */
    @Override
    public void disabledPeriodic() {
        // The framework only polls the Limelight once the OpMode is running, so poll it here.
        robot.limelight.periodic();
        robot.limelight.readPose(this::applyLimelightStart).start();
        showRegressionTelemetry();
        telemetry.addData("Start position from", startPoseSource);
        telemetry.addData("Limelight status", limelightStatus);
        telemetry.addData("Samples file", samplesFile.getAbsolutePath());
        super.disabledPeriodic();
    }

    private void applyLimelightStart(Limelight.PoseReading reading) {
        limelightStatus = reading.status;
        Pose pose = reading.pose;
        if (pose == null) return;
        setOdometryPose(pose);
        startPoseSource = String.format("Limelight  X %.1f  Y %.1f  H %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void end() {
        robot.limelight.close();
        super.end();
    }

    @Override
    public void start() {
        super.start();
        CommandGamepad pad = new CommandGamepad(gamepad1);
        pad.x().onTrue(instant(this::recordSample));
        pad.dpadUp().onTrue(instant(() -> adjustTarget(VELOCITY_STEP_TICKS_PER_SEC)));
        pad.dpadDown().onTrue(instant(() -> adjustTarget(-VELOCITY_STEP_TICKS_PER_SEC)));
        pad.dpadLeft().onTrue(instant(this::deleteLastSample));
    }

    @Override
    public void periodic() {
        // Added before super.periodic(), which sends the telemetry update.
        showRegressionTelemetry();
        super.periodic();
    }

    private void showRegressionTelemetry() {
        telemetry.addData("Data points", samples.size());
        telemetry.addData("Equation", equation);
        telemetry.addData("Fit quality", fitQuality);
        telemetry.addData("Target speed (dpad up/down)", "%.0f ticks/s", targetTicksPerSec);
        telemetry.addData("Measured speed", "%.0f ticks/s", robot.shooter.getRightVelocityTicksPerSecond());
        double distance = currentDistanceIn();
        telemetry.addData("Distance to goal (X records)",
                Double.isNaN(distance) ? "no pose" : String.format("%.1f in", distance));
        telemetry.addData("Last action", message);
    }

    private void adjustTarget(double delta) {
        targetTicksPerSec += delta;
        // If the flywheel is already being driven by the trigger, apply the new speed right away.
        if (gamepad1.right_trigger > TeleOpConstants.TRIGGER_THRESHOLD) {
            robot.shooter.setVelocityTicksPerSecond(targetTicksPerSec).schedule();
        }
    }

    /** Distance from the turret pivot to the goal for the current pose, or NaN without a pose. */
    private double currentDistanceIn() {
        Pose pose = robotPose();
        if (pose == null) return Double.NaN;
        return TurretKinematics.distanceToTarget(pose.x(), pose.y(), pose.heading(), isBlueAlliance());
    }

    private void recordSample() {
        double distance = currentDistanceIn();
        if (Double.isNaN(distance)) {
            message = "Not recorded: no robot pose";
            return;
        }
        double measured = robot.shooter.getRightVelocityTicksPerSecond();
        boolean needsHeader = !samplesFile.exists() || samplesFile.length() == 0;
        try (FileWriter writer = new FileWriter(samplesFile, true)) {
            if (needsHeader) writer.write(CSV_HEADER + "\n");
            writer.write(String.format("%.3f,%.1f,%.1f\n", distance, targetTicksPerSec, measured));
        } catch (IOException exception) {
            message = "Write failed: " + exception.getMessage();
            return;
        }
        samples.add(new double[]{distance, targetTicksPerSec, measured});
        message = String.format("Recorded #%d: %.1f in @ %.0f ticks/s", samples.size(), distance, targetTicksPerSec);
        refit();
    }

    private void deleteLastSample() {
        if (samples.isEmpty()) {
            message = "No samples to delete";
            return;
        }
        samples.remove(samples.size() - 1);
        try (FileWriter writer = new FileWriter(samplesFile, false)) {
            writer.write(CSV_HEADER + "\n");
            for (double[] sample : samples) {
                writer.write(String.format("%.3f,%.1f,%.1f\n", sample[0], sample[1], sample[2]));
            }
        } catch (IOException exception) {
            message = "Delete failed on disk: " + exception.getMessage();
            return;
        }
        message = "Deleted last sample";
        refit();
    }

    /** Refits target speed against distance from the samples and updates the saved fit. */
    private void refit() {
        List<Double> distances = new ArrayList<>();
        List<Double> speeds = new ArrayList<>();
        for (double[] sample : samples) {
            distances.add(sample[0]);
            speeds.add(sample[1]);
        }
        try {
            LinearRegression fit = LinearRegression.fit(distances, speeds);
            equation = String.format("speed = %.3f * dist + %.2f", fit.slope, fit.intercept);
            fitQuality = Double.isNaN(fit.rSquared)
                    ? "R^2 n/a (all speeds equal)"
                    : String.format("R^2 %.3f", fit.rSquared);
            try (FileWriter writer = new FileWriter(fitFile, false)) {
                writer.write(String.format("slope=%.6f\nintercept=%.6f\nr_squared=%.6f\nsamples=%d\n",
                        fit.slope, fit.intercept, fit.rSquared, fit.count));
            } catch (IOException exception) {
                message = "Fit not saved: " + exception.getMessage();
            }
        } catch (IllegalArgumentException exception) {
            equation = "none yet";
            fitQuality = exception.getMessage();
        }
    }

    private List<double[]> readSamples() throws IOException {
        List<double[]> loaded = new ArrayList<>();
        if (!samplesFile.exists()) return loaded;
        try (BufferedReader reader = new BufferedReader(new FileReader(samplesFile))) {
            String line;
            while ((line = reader.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("distance_in")) continue;
                String[] parts = line.split(",");
                if (parts.length < 3) continue;
                try {
                    loaded.add(new double[]{
                            Double.parseDouble(parts[0].trim()),
                            Double.parseDouble(parts[1].trim()),
                            Double.parseDouble(parts[2].trim())});
                } catch (NumberFormatException ignored) {
                    // Skip a hand-edited line that does not parse.
                }
            }
        }
        return loaded;
    }
}
