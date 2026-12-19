package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.AutonomousPose;
import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.Mechanism.Turret;
import org.firstinspires.ftc.teamcode.RobotConstants.TeleOpConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;
import dev.nextftc.robot.triggers.CommandGamepad;

public abstract class fullTestNextFTC extends NextOpMode {
    /** Same pipelines AllianceAuto uses. */
    private static final int LIMELIGHT_BLUE_PIPELINE = 3;
    private static final int LIMELIGHT_RED_PIPELINE = 4;


    private final KillerInstinctRobot robot;
    private final boolean blueAlliance;
    private final String seedDescription;
    private final String turretStartDescription;
    private PinpointLocalizer turretOdometry;
    private Pose lastPose;
    private String turretPoseFault = "";
    private Boolean blockerBlocked;
    private boolean turretTracking = true;
    private String relocalizeMessage = "";


    protected fullTestNextFTC(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot, new OpModeHook() {
            @Override public void afterEnd() {
                robot.turret.stop();
                robot.limelight.close();
            }
        });
        this.robot = robot;
        this.blueAlliance = blueAlliance;
        AutonomousPose saved = AutonomousPose.take(blueAlliance);
        Pose autonomousPose = saved == null ? null : saved.pose;
        seedDescription = autonomousPose == null ? "Alliance default"
                : String.format("Autonomous (%.1f, %.1f, %.0f deg)", autonomousPose.x(), autonomousPose.y(),
                        Math.toDegrees(autonomousPose.heading()));
        if (saved != null && saved.turretClockwiseDeg != null) {
            robot.turret.initializeAt(hardwareMap, saved.turretClockwiseDeg);
            turretStartDescription = String.format("Autonomous (%.1f deg CW)", saved.turretClockwiseDeg);
        } else {
            robot.turret.initializeForward(hardwareMap);
            turretStartDescription = "Forward (0 deg)";
        }
        robot.limelight.configure(hardwareMap, blueAlliance ? LIMELIGHT_BLUE_PIPELINE : LIMELIGHT_RED_PIPELINE);
        try {
            // Pose-only localizer: do not construct a Follower that can stop the drive motors.
            turretOdometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            turretOdometry.setPose(autonomousPose != null ? autonomousPose : new Pose(
                    blueAlliance ? TurretConstants.BLUE_START_X_IN : TurretConstants.START_X_IN,
                    blueAlliance ? TurretConstants.BLUE_START_Y_IN : TurretConstants.START_Y_IN,
                    Math.toRadians(blueAlliance ? TurretConstants.BLUE_START_HEADING_DEG
                            : TurretConstants.START_HEADING_DEG)));
        } catch (RuntimeException exception) {
            turretPoseFault = exception.toString();
            robot.turret.stop();
        }
    }

    @Override
    public void disabledPeriodic() {
        robot.turret.stop();
        if (turretPoseFault.isEmpty()) {
            telemetry.addData("Starting pose", seedDescription);
        }
        telemetry.addData("Starting turret", turretStartDescription);
        if (verboseTelemetry()) {
            telemetry.addLine("Turret tracking begins at START.");
        }
        updateTurret(false);
        telemetry.update();
    }

    @Override
    public void start() {
        blockerBlocked = true;
        robot.blocker.block().schedule();
        robot.limelight.start();
        robot.drivetrain.drive(gamepad1, gamepad2).schedule();

        configureDriverControls(new CommandGamepad(gamepad1));
    }

    /**
     * All gamepad1 bindings live here. Each one is an edge-triggered NextFTC binding;
     * the analog triggers and bumpers use onChange with a lazy command so the command
     * is rebuilt from the live button state (right side wins when both are held).
     */
    private void configureDriverControls(CommandGamepad driver) {
        driver.a().onTrue(lazy(this::autoshoot));
        driver.b().onTrue(instant(() -> turretTracking = !turretTracking));
        driver.y().onTrue(robot.blocker.allowFeed());
        driver.x().onTrue(instant(this::relocalizeFromHive));

        Command updateShooter = lazy(this::shooterCommand);
        driver.rightTrigger().isOver(TeleOpConstants.TRIGGER_THRESHOLD).onChange(updateShooter);
        driver.leftTrigger().isOver(TeleOpConstants.TRIGGER_THRESHOLD).onChange(updateShooter);

        Command updateIntake = lazy(() -> robot.intake.setSuck(intakeInput()));
        driver.rightBumper().onChange(updateIntake);
        driver.leftBumper().onChange(updateIntake);
    }

    @Override
    public void periodic() {
        updateTurret(true);
        updateBlockerGate();

//        if (gamepad1.x) {
//            telemetry.addData("Flower Pos: ", robot.flower.getRightPosition());
//            if (robot.flower.getRightPosition() == 0.025) {
//                robot.flower.up().schedule();
//            }
//            else {
//                robot.flower.down().schedule();
//            }
//        }


        if (verboseTelemetry()) {
            telemetry.addData("Right shooter velocity", "%.3f",
                    robot.shooter.getRightVelocityTicksPerSecond());
            telemetry.addData("Left shooter velocity", "%.3f",
                    robot.shooter.getLeftVelocityTicksPerSecond());
            telemetry.addData("Intake power", "%.2f", intakeInput());
//        telemetry.addData("Flower Right Pos :", robot.flower.getRightPosition());
//        telemetry.addData("Flower Left Pos: ", robot.flower.getLeftPosition());
            if (blockerBlocked != null) {
                telemetry.addData("Blocker target", blockerBlocked ? "Blocking" : "Feed");
            }
//        telemetry.addData("Flower target position", "%.2f", robot.flower.getRightPosition());
        }
        if (turretPoseFault.isEmpty()) {
            telemetry.addData("Starting pose", seedDescription);
        }
        telemetry.addData("Starting turret", turretStartDescription);
        telemetry.addData("Limelight", robot.limelight.frameStatus());
        if (!relocalizeMessage.isEmpty()) telemetry.addData("Relocalize (X)", relocalizeMessage);
        telemetry.update();
    }

    private void updateTurret(boolean tracking) {
        if (turretOdometry != null && turretPoseFault.isEmpty()) {
            try {
                turretOdometry.update();
                Pose pose = turretOdometry.state().pose();
                lastPose = pose;
                if (tracking) {
                    if (turretTracking) aimTurret(robot.turret, pose, turretOdometry.state().velocity(), blueAlliance);
                }
                if (verboseTelemetry()) {
                    telemetry.addData("Robot X / Y / heading", "%.2f / %.2f / %.1f deg",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                }
            } catch (RuntimeException exception) {
                turretPoseFault = exception.toString();
                robot.turret.stop();
            }
        }
        // Returning to the encoder's forward zero does not require a field pose.
        if (tracking && !turretTracking) robot.turret.holdForward();
        else if (tracking && !turretPoseFault.isEmpty()) robot.turret.stop();
        if (!verboseTelemetry()) {
            // Reduced view: only show a problem that stops the pose from working.
            if (!turretPoseFault.isEmpty()) telemetry.addData("Pose fault", turretPoseFault);
            return;
        }
        TurretKinematics.Aim aim = robot.turret.aim();
        telemetry.addData("Turret mode (B toggles)", turretTracking ? "Tracking" : "Return / hold 0 degrees");
        telemetry.addData("Turret alliance", blueAlliance ? "BLUE" : "RED");
        if (aim != null) {
            telemetry.addData("Turret center-zone hold", aim.centerZone);
            telemetry.addData("Turret target", "%s (%.2f, %.2f)", aim.away ? "Scoring" : "Audience", aim.targetX, aim.targetY);
            telemetry.addData("Turret aim reachable", aim.reachable);
            telemetry.addData("Turret requested / limited deg", "%.1f / %.1f",
                    Math.toDegrees(aim.requestedRad), Math.toDegrees(aim.limitedRad));
        }
        telemetry.addData("Turret angle / target ticks / power", "%.1f / %.1f / %.3f",
                robot.turret.angleDeg(), robot.turret.targetTicks(), robot.turret.power());
        telemetry.addData("Turret fault", robot.turret.fault().isEmpty() ? "none" : robot.turret.fault());
        telemetry.addData("Turret pose fault", turretPoseFault.isEmpty() ? "none" : turretPoseFault);
    }

    protected void aimTurret(Turret turret, Pose pose, Velocity velocity, boolean blue) {
        turret.aimAt(pose, blue);
    }

    /**
     * X button: replaces the odometry pose with the Limelight HIVE-solver pose, but only when a
     * fresh, valid solution is available. Otherwise the pose is left alone and the reason shown.
     */
    private void relocalizeFromHive() {
        if (turretOdometry == null || !turretPoseFault.isEmpty()) {
            relocalizeMessage = "Failed: odometry unavailable";
            return;
        }
        robot.limelight.readPose(reading -> {
            if (reading.pose == null || !robot.limelight.hasBlueScoringObservation()) {
                relocalizeMessage = "Failed: " + reading.status;
                return;
            }
            try {
                turretOdometry.setPose(reading.pose);
                lastPose = reading.pose;
                relocalizeMessage = String.format("Set to %.1f, %.1f, %.0f deg",
                        reading.pose.x(), reading.pose.y(), Math.toDegrees(reading.pose.heading()));
            } catch (RuntimeException exception) {
                turretPoseFault = exception.toString();
                robot.turret.stop();
                relocalizeMessage = "Failed: " + exception.getMessage();
            }
        }).start();
    }

    /** Latest field pose from the turret odometry, or null if it is unavailable or faulted. */
    protected Pose robotPose() {
        return turretPoseFault.isEmpty() ? lastPose : null;
    }

    /**
     * Whether to print the full set of drive, shooter, intake and turret telemetry.
     * Subclasses that show their own focused telemetry can return false.
     */
    protected boolean verboseTelemetry() {
        return true;
    }

    protected boolean isBlueAlliance() {
        return blueAlliance;
    }

    /** Flywheel speed used while the right trigger is held. Subclasses can override it. */
    protected double shootTicksPerSec() {
        return TeleOpConstants.SHOOT_TICKS_PER_SEC;
    }

    /** Flywheel speed used by the A-button autoshoot, read when it is pressed. Subclasses can override it. */
    protected double autoshootTicksPerSec() {
        return TeleOpConstants.AUTOSHOOT_TICKS_PER_SEC;
    }

    /** Blocker follows flywheel speed every loop, so it overrides manual blocker commands. */
    private void updateBlockerGate() {
        if (TeleOpConstants.BLOCKER_OPEN_TICKS_PER_SEC > robot.shooter.getRightVelocityTicksPerSecond()) {
            robot.blocker.block().schedule();
        } else {
            robot.blocker.allowFeed().schedule();
        }
    }

    /** Shooter command for the current trigger state: right = shoot, left = reverse, none = stop. */
    private Command shooterCommand() {
        double velocity = 0.0;
        if (gamepad1.right_trigger > TeleOpConstants.TRIGGER_THRESHOLD) {
            velocity = shootTicksPerSec();
        } else if (gamepad1.left_trigger > TeleOpConstants.TRIGGER_THRESHOLD) {
            velocity = TeleOpConstants.REVERSE_TICKS_PER_SEC;
        }
        return velocity == 0.0
                ? robot.shooter.stop()
                : robot.shooter.setVelocityTicksPerSecond(velocity);
    }

    /** Intake power for the current bumper state: right = in, left = out, none = off. */
    private double intakeInput() {
        if (gamepad1.right_bumper) return TeleOpConstants.INTAKE_POWER;
        if (gamepad1.left_bumper) return -TeleOpConstants.INTAKE_POWER;
        return 0.0;
    }

    private Command toggleBlocker() {
        blockerBlocked = !Boolean.TRUE.equals(blockerBlocked);
        return blockerBlocked ? robot.blocker.block() : robot.blocker.allowFeed();
    }

    private Command autoshoot() {
        return RobotCommands.shoot(robot, autoshootTicksPerSec(),
                TeleOpConstants.AUTOSHOOT_SPIN_UP_MS, TeleOpConstants.AUTOSHOOT_FEED_MS);
    }
}
