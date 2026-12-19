package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.Turret;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.RobotConstants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.util.ShooterFit;

import java.io.IOException;

/**
 * Experimental shoot-on-the-move for either alliance (see BlueShootOnTheMove and RedShootOnTheMove).
 *
 * Each loop it solves the shot iteratively, the way Team 7759 describes:
 *   1. Estimate the ball's flight time from the distance to the goal.
 *   2. Predict where the robot will be after that flight time (position + velocity * time).
 *   3. Measure the distance to the goal from that predicted position.
 *   4. Re-estimate the flight time from the new distance, and repeat until it stops changing.
 *
 * The turret aims with the converged flight time, so it leads the goal by the robot's own motion.
 * The flywheel speed comes from the line saved by the Shooter Regression OpModes, evaluated at
 * the converged distance. The right trigger follows it while held, and the A autoshoot uses it.
 * Without a saved line or a pose it falls back to the normal fixed speeds, and says so.
 */
@Configurable
public abstract class ShootOnTheMove extends fullTestNextFTC {
    // Provisional flight-time model, NOT measured: flightTime = base + perInch * distance.
    // Replace with measured flight times per distance. Set perInch to zero and base to a single
    // number for a constant flight time, or both to zero to compare uncompensated tracking.
    public static volatile double flightTimeBaseSeconds = 0.2;
    public static volatile double flightTimePerInchSeconds = 0.0025;
    /** Turn on in Panels to show the flight-time, velocity and shot-speed lines again. */
    public static volatile boolean showDebugTelemetry = false;

    private static final int MAX_ITERATIONS = 8;
    private static final double CONVERGED_SECONDS = 0.001;
    /** Turret kinematics accepts flight times from 0 to 2 seconds. */
    private static final double MAX_FLIGHT_SECONDS = 2.0;
    /** A lead solution older than this is not used for the flywheel speed. */
    private static final long STALE_SOLUTION_NS = 200_000_000L;
    /** Re-command the flywheel while the trigger is held only when the target moves this much. */
    private static final double RECOMMAND_THRESHOLD_TICKS_PER_SEC = 10;

    private final KillerInstinctRobot robot;
    private final ShooterFit fit;
    private final String fitProblem;

    private double leadDistanceIn = Double.NaN;
    private double leadFlightSeconds;
    private int leadIterations;
    private long leadSolvedAtNs;
    private double lastCommandedTicksPerSec = Double.NaN;

    protected ShootOnTheMove(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot, blueAlliance);
        this.robot = robot;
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
    protected void aimTurret(Turret turret, Pose pose, Velocity velocity, boolean blue) {
        double flightTime;
        try {
            flightTime = solveLead(pose, velocity, blue);
        } catch (RuntimeException exception) {
            // Bad pose or velocity: fall back to plain tracking and ignore any old solution.
            leadDistanceIn = Double.NaN;
            turret.aimAt(pose, blue);
            if (showDebugTelemetry) telemetry.addData("Lead solve failed", exception.getMessage());
            return;
        }
        turret.aimAtMoving(pose, blue, velocity, flightTime);

        if (!showDebugTelemetry) return;
        telemetry.addData("Flight time / iterations", "%.3f s / %d", flightTime, leadIterations);
        telemetry.addData("Field velocity X / Y / turn", "%.2f / %.2f in/s / %.2f rad/s",
                velocity.vx, velocity.vy, velocity.omega);
        TurretKinematics.Aim aim = turret.aim();
        if (aim != null) {
            telemetry.addData("Compensated aim X / Y", "%.2f / %.2f", aim.aimX, aim.aimY);
            telemetry.addData("Velocity aim shift X / Y inches", "%.2f / %.2f",
                    aim.aimX - aim.targetX, aim.aimY - aim.targetY);
        }
    }

    /**
     * Iterates flight time and distance to a fixed point and records the result.
     *
     * @return the converged flight time in seconds
     */
    private double solveLead(Pose pose, Velocity velocity, boolean blue) {
        double distance = TurretKinematics.distanceToTarget(pose.x(), pose.y(), pose.heading(), blue);
        double flightTime = flightTimeFor(distance);
        int iterations = 0;
        for (int i = 0; i < MAX_ITERATIONS; i++) {
            iterations++;
            // Where the robot will be when the ball arrives, and how far the goal is from there.
            double predictedX = pose.x() + velocity.vx * flightTime;
            double predictedY = pose.y() + velocity.vy * flightTime;
            distance = TurretKinematics.distanceToTarget(predictedX, predictedY, pose.heading(), blue);
            double next = flightTimeFor(distance);
            boolean converged = Math.abs(next - flightTime) < CONVERGED_SECONDS;
            flightTime = next;
            if (converged) break;
        }
        leadDistanceIn = distance;
        leadFlightSeconds = flightTime;
        leadIterations = iterations;
        leadSolvedAtNs = System.nanoTime();
        return flightTime;
    }

    private static double flightTimeFor(double distanceIn) {
        double seconds = flightTimeBaseSeconds + flightTimePerInchSeconds * distanceIn;
        return Math.max(0.0, Math.min(MAX_FLIGHT_SECONDS, seconds));
    }

    @Override
    protected boolean verboseTelemetry() {
        return false;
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
    public void periodic() {
        followDistanceWhileShooting();
        showShotTelemetry();
        showAimDiagnostics();
        super.periodic();
    }

    /** The only lines shown by default: alliance, turret target and robot pose. */
    private void showAimDiagnostics() {
        telemetry.addData("Turret alliance", isBlueAlliance() ? "BLUE" : "RED");
        TurretKinematics.Aim aim = robot.turret.aim();
        if (aim != null) {
            if (aim.centerZone) {
                telemetry.addData("Turret aim", "Center hold");
            } else {
                telemetry.addData("Turret aim", "%s (%.2f, %.2f)%s", aim.away ? "Scoring" : "Audience",
                        aim.aimX, aim.aimY, aim.reachable ? "" : " LIMIT");
            }
        }
        Pose pose = robotPose();
        if (pose != null) {
            telemetry.addData("Robot X / Y / heading", "%.2f / %.2f / %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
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
        if (!showDebugTelemetry) return;
        if (fit == null) {
            telemetry.addData("Shot equation", "none, using fixed speed");
            telemetry.addData("Fit file", fitProblem);
        } else {
            telemetry.addData("Shot equation", String.format("speed = %.3f * dist + %.2f  (R^2 %.3f, n=%d)",
                    fit.slope, fit.intercept, fit.rSquared, fit.samples));
        }
        double distance = shotDistanceIn();
        telemetry.addData("Shot distance (after lead)",
                Double.isNaN(distance) ? "no pose" : String.format("%.1f in", distance));
        telemetry.addData("Shot speed", String.format("%.0f ticks/s", predictedTicksPerSec()));
    }

    /**
     * Distance the shot speed should be based on: the converged lead distance while the turret is
     * tracking, otherwise the plain distance from the current pose. NaN without a pose.
     */
    private double shotDistanceIn() {
        if (!Double.isNaN(leadDistanceIn) && System.nanoTime() - leadSolvedAtNs < STALE_SOLUTION_NS) {
            return leadDistanceIn;
        }
        Pose pose = robotPose();
        if (pose == null) return Double.NaN;
        try {
            return TurretKinematics.distanceToTarget(pose.x(), pose.y(), pose.heading(), isBlueAlliance());
        } catch (RuntimeException exception) {
            return Double.NaN;
        }
    }

    /** Speed for the shot distance, limited to a safe range; the fixed teleop speed as a fallback. */
    private double predictedTicksPerSec() {
        double distance = shotDistanceIn();
        if (fit == null || Double.isNaN(distance)) return TeleOpConstants.SHOOT_TICKS_PER_SEC;
        double speed = 0.97 * fit.speedAt(distance);
        return Double.isNaN(speed) ? TeleOpConstants.SHOOT_TICKS_PER_SEC : speed;
    }
}