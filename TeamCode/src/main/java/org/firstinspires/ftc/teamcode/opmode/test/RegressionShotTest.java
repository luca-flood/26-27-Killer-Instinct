package org.firstinspires.ftc.teamcode.opmode.test;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.RobotConstants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.opmode.TeleOp.fullTestNextFTC;
import org.firstinspires.ftc.teamcode.util.ShooterFit;

import java.io.IOException;

/**
 * Teleop that sets the flywheel speed from the distance to the goal, using the line saved by the
 * Shooter Regression OpModes (speed = slope * distance + intercept). Like those OpModes, it
 * starts at the regression start position, not the normal teleop start.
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
    /** Re-command the flywheel while the trigger is held only when the target moves this much. */
    private static final double RECOMMAND_THRESHOLD_TICKS_PER_SEC = 10;

    private final KillerInstinctRobot robot;
    private final ShooterFit fit;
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

        ShooterFit loaded = null;
        String problem = "";
        try {
            loaded = ShooterFit.loadSaved();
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
        showShotTelemetry();
        super.disabledPeriodic();
    }

    @Override
    public void periodic() {
        followDistanceWhileShooting();
        showShotTelemetry();
        super.periodic();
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
        double raw = fit.rawSpeedAt(distance);
        double used = predictedTicksPerSec();
        return raw == used
                ? String.format("%.0f ticks/s", used)
                : String.format("%.0f ticks/s (limited from %.0f)", used, raw);
    }

    /** Speed for the current distance, limited to a safe range; the fixed teleop speed as a fallback. */
    private double predictedTicksPerSec() {
        double distance = currentDistanceIn();
        if (fit == null || Double.isNaN(distance)) return TeleOpConstants.SHOOT_TICKS_PER_SEC;
        double speed = fit.speedAt(distance);
        return Double.isNaN(speed) ? TeleOpConstants.SHOOT_TICKS_PER_SEC : speed;
    }

    /** Distance from the turret pivot to the goal for the current pose, or NaN without a pose. */
    private double currentDistanceIn() {
        Pose pose = robotPose();
        if (pose == null) return Double.NaN;
        return TurretKinematics.distanceToTarget(pose.x(), pose.y(), pose.heading(), isBlueAlliance());
    }
}
