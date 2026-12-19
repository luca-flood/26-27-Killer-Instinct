package org.firstinspires.ftc.teamcode.opmode.test;

import static org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants.RED_AUDIENCE_X_IN;
import static org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants.RED_AUDIENCE_Y_IN;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.RobotConstants.ShooterConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Red HIVE Shot Calibration", group = "Tests")
public final class RedHiveCalibration extends NextOpMode {
    private static final int PIPELINE = 3;
    private static final double CENTER_IN = TurretConstants.FIELD_SPAN_IN / 2.0;
    // Treat the existing HIVE target as the center of the Red Audience entry.
    // The entry faces lower Pedro Y. Project the nominal 12 in depth onto the field.
    private static final double CELL_HALF_WIDTH_IN = 10.0;
    private static final double CELL_DEPTH_IN = 12.0 * Math.cos(Math.toRadians(30.0));
    private static final double START_RPM = 1360.0 * 60.0 / ShooterConstants.TICKS_PER_REV;

    private static final double FEED_HOLD_TOLERANCE_RPM = 75.0;

    private final KillerInstinctRobot robot;
    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private String pinpointStatus = "Unavailable";
    private double targetRpm = START_RPM;
    private double commandedRpm;
    private double intakePower;
    private boolean previousA;
    private boolean feeding;
    private String poseFault = "";

    public RedHiveCalibration(KillerInstinctRobot robot) {
        super(robot);
        this.robot = robot;
        robot.turret.initializeForward(hardwareMap);
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
            PinpointLocalizer initialized = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            initialized.setPose(new Pose(CENTER_IN, CENTER_IN,
                    Math.atan2(RED_AUDIENCE_Y_IN - CENTER_IN, RED_AUDIENCE_X_IN - CENTER_IN)));
            localizer = initialized;
        } catch (RuntimeException exception) {
            poseFault = exception.toString();
        }
    }

    @Override
    public void disabledPeriodic() {
        robot.turret.stop();
        showPinpoint(readPinpoint());
        telemetry.addLine("Place robot at field center facing Red Audience HIVE. Set turret forward before INIT.");
        telemetry.addLine("RT flywheel | RB intake | LB reverse intake | A +20 RPM | B 0 RPM");
        telemetry.update();
    }

    @Override
    public void start() {
        previousA = gamepad1.a;
        robot.blocker.block().schedule();
        robot.drivetrain.drive(gamepad1, gamepad2).schedule();
        robot.limelight.configure(hardwareMap, PIPELINE);
        robot.limelight.start();
    }

    @Override
    public void periodic() {
        Pose pose = readPinpoint();
        WallTarget target = pose == null ? null : selectWallTarget(pose);
        if (target != null) robot.turret.aimAtFieldPoint(pose, target.x, target.y);
        else robot.turret.stop();
        if (gamepad1.a && !previousA) targetRpm += 20.0;
        previousA = gamepad1.a;
        boolean spin = gamepad1.right_trigger >= 0.5;
        double requestedRpm = spin ? targetRpm : 0.0;
        if (requestedRpm != commandedRpm) {
            commandedRpm = requestedRpm;
            if (spin) robot.shooter.goToRPM(commandedRpm).schedule();
            else robot.shooter.stop().schedule();
        }

        double power = gamepad1.right_bumper ? 0.95 : gamepad1.left_bumper ? -0.95 : 0.0;
        if (power != intakePower) {
            intakePower = power;
            robot.intake.setSuck(power).schedule();
        }

        double measuredRpm = robot.shooter.getRPM();
        TurretKinematics.Aim aim = robot.turret.aim();
        boolean aimed = target != null && aim != null && aim.reachable && robot.turret.fault().isEmpty()
                && Math.abs(robot.turret.angleDeg() - Math.toDegrees(aim.limitedRad)) <= 3.0;
        double feedTolerance = feeding ? FEED_HOLD_TOLERANCE_RPM : ShooterConstants.RPM_TOLERANCE;
        boolean ready = spin && aimed && Math.abs(measuredRpm - targetRpm) <= feedTolerance;
        if (ready != feeding) {
            feeding = ready;
            if (feeding) robot.blocker.allowFeed().schedule();
            else robot.blocker.block().schedule();
        }

        telemetry.addData("Target RPM", "%.2f", targetRpm);
        telemetry.addData("Measured RPM", "%.2f", measuredRpm);
        telemetry.addData("Flywheel / feed ready", "%s / %s", spin, ready);
        showPinpoint(pose);
        if (target != null) {
            telemetry.addData("HIVE wall / target X / Y (in)", "%s / %.2f / %.2f",
                    target.wall, target.x, target.y);
        } else if (pose != null) {
            telemetry.addData("HIVE wall", "Approach from the lower-Y entry side");
        }
        double range = robot.limelight.redTagRangeIn();
        telemetry.addData("Limelight pipeline 3 red tag range (in)",
                Double.isFinite(range) ? String.format(java.util.Locale.US, "%.2f", range) : "No fresh red tag");
        telemetry.addData("Turret angle (deg) / aligned", "%.2f / %s", robot.turret.angleDeg(), aimed);
        if (!robot.turret.fault().isEmpty()) telemetry.addData("Turret fault", robot.turret.fault());
        telemetry.update();
    }

    private static final class WallTarget {
        final String wall;
        final double x;
        final double y;

        WallTarget(String wall, double x, double y) {
            this.wall = wall;
            this.x = x;
            this.y = y;
        }
    }

    private static WallTarget selectWallTarget(Pose pose) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double pivotX = pose.x() + cos * TurretConstants.PIVOT_FORWARD_IN
                - sin * TurretConstants.PIVOT_LEFT_IN;
        double pivotY = pose.y() + sin * TurretConstants.PIVOT_FORWARD_IN
                + cos * TurretConstants.PIVOT_LEFT_IN;
        double hiveX = RED_AUDIENCE_X_IN;
        double hiveY = RED_AUDIENCE_Y_IN;
        double inward = hiveY - pivotY;
        if (inward <= 0.0) return null;

        // Aim at the back center when its sightline clears the entry. Otherwise keep
        // the entry crossing inside the opening and extend the ray to the first wall.
        double shooterOffset = pivotX - hiveX;
        double backCenterEntry = shooterOffset * CELL_DEPTH_IN / (inward + CELL_DEPTH_IN);
        double entryLimit = CELL_HALF_WIDTH_IN - 4.5;
        double entryOffset = Math.max(-entryLimit, Math.min(entryLimit, backCenterEntry));
        double lateral = entryOffset - shooterOffset;
        double backTime = CELL_DEPTH_IN / inward;
        double backOffset = entryOffset + lateral * backTime;
        if (Math.abs(backOffset) <= CELL_HALF_WIDTH_IN) {
            return new WallTarget("Back", hiveX + backOffset, hiveY + CELL_DEPTH_IN);
        }
        double sideOffset = Math.copySign(CELL_HALF_WIDTH_IN, lateral);
        double sideTime = (sideOffset - entryOffset) / lateral;
        return new WallTarget(lateral < 0 ? "Low-X side" : "High-X side",
                hiveX + sideOffset, hiveY + inward * sideTime);
    }

    private void showPinpoint(Pose pose) {
        telemetry.addData("Pinpoint status", pinpointStatus);
        if (pose != null) {
            telemetry.addData("Pinpoint X / Y (in), heading (deg)", "%.2f / %.2f / %.2f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Pinpoint distance to Red Audience HIVE (in)", "%.2f",
                    Math.hypot(RED_AUDIENCE_X_IN - pose.x(), RED_AUDIENCE_Y_IN - pose.y()));
        } else {
            telemetry.addData("Pinpoint fault", poseFault);
        }
    }

    private Pose readPinpoint() {
        if (localizer == null) return null;
        try {
            localizer.update();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            pinpointStatus = status.name();
            if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
                poseFault = pinpointStatus;
                return null;
            }
            Pose pose = localizer.state().pose();
            if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                    || !Double.isFinite(pose.heading())) {
                throw new IllegalStateException("Invalid Pinpoint pose");
            }
            poseFault = "";
            return pose;
        } catch (RuntimeException exception) {
            pinpointStatus = "Read failed";
            poseFault = exception.toString();
            return null;
        }
    }

    @Override
    public void end() {
        robot.turret.stop();
        robot.shooter.stop().start();
        robot.blocker.block().start();
        robot.intake.sleep().start();
        robot.limelight.close();
    }
}
