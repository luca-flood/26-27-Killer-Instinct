package org.firstinspires.ftc.teamcode.opmode.TeleOp;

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
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import org.firstinspires.ftc.teamcode.Mechanism.Turret;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.OpModeHook;
import dev.nextftc.robot.triggers.CommandGamepad;

public abstract class fullTestNextFTC extends NextOpMode {

    private static final double SHOOTER_TRIGGER_THRESHOLD = 0.5;

    private final KillerInstinctRobot robot;
    private final boolean blueAlliance;
    private final boolean seededFromAuto;
    private PinpointLocalizer turretOdometry;
    private String turretPoseFault = "";
    private double commandedVelocity;
    private double intakePower;
    private Boolean blockerBlocked;
    private boolean turretTracking = true;


    protected fullTestNextFTC(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot, new OpModeHook() {
            @Override public void afterEnd() { robot.turret.stop(); }
        });
        this.robot = robot;
        this.blueAlliance = blueAlliance;
        Pose autonomousPose = AutonomousPose.take(blueAlliance);
        seededFromAuto = autonomousPose != null;
        robot.turret.initializeForward(hardwareMap);
        try {
            // Pose-only localizer: do not construct a Follower that can stop the drive motors.
            turretOdometry = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            turretOdometry.setPose(seededFromAuto ? autonomousPose : new Pose(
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
            telemetry.addData("Starting pose", seededFromAuto ? "Autonomous" : "Alliance default");
        }
        telemetry.addLine("Turret forward zero captured at INIT. Tracking begins at START.");
        updateTurret(false);
        telemetry.update();
    }

    @Override
    public void start() {
        blockerBlocked = true;
        robot.blocker.block().schedule();
        robot.drivetrain.drive(gamepad1, gamepad2).schedule();

        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.b().onTrue(com.pedropathing.ivy.commands.Commands.instant(
                () -> turretTracking = !turretTracking));

    }

    @Override
    public void periodic() {
        updateTurret(true);
        updateShooter();
        updateIntake();

        if (gamepad1.a){
            telemetry.addLine("Running Autoshoot");
            autoshoot().schedule();
        }

        if (gamepad1.y){
            robot.blocker.allowFeed().schedule();
        }

//        if (gamepad1.x) {
//            telemetry.addData("Flower Pos: ", robot.flower.getRightPosition());
//            if (robot.flower.getRightPosition() == 0.025) {
//                robot.flower.up().schedule();
//            }
//            else {
//                robot.flower.down().schedule();
//            }
//        }


        telemetry.addData("Right shooter velocity", "%.3f",
                robot.shooter.getRightVelocityTicksPerSecond());
        telemetry.addData("Left shooter velocity", "%.3f",
                robot.shooter.getLeftVelocityTicksPerSecond());
        telemetry.addData("Intake power", "%.2f", intakePower);
//        telemetry.addData("Flower Right Pos :", robot.flower.getRightPosition());
//        telemetry.addData("Flower Left Pos: ", robot.flower.getLeftPosition());
        if (blockerBlocked != null) {
            telemetry.addData("Blocker target", blockerBlocked ? "Blocking" : "Feed");
        }
//        telemetry.addData("Flower target position", "%.2f", robot.flower.getRightPosition());
        telemetry.update();
    }

    private void updateTurret(boolean tracking) {
        if (turretOdometry != null && turretPoseFault.isEmpty()) {
            try {
                turretOdometry.update();
                Pose pose = turretOdometry.state().pose();
                if (tracking) {
                    if (turretTracking) aimTurret(robot.turret, pose, turretOdometry.state().velocity(), blueAlliance);
                }
                telemetry.addData("Robot X / Y / heading", "%.2f / %.2f / %.1f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            } catch (RuntimeException exception) {
                turretPoseFault = exception.toString();
                robot.turret.stop();
            }
        }
        // Returning to the encoder's forward zero does not require a field pose.
        if (tracking && !turretTracking) robot.turret.holdForward();
        else if (tracking && !turretPoseFault.isEmpty()) robot.turret.stop();
        TurretKinematics.Aim aim = robot.turret.aim();
        telemetry.addData("Turret mode (B toggles)", turretTracking ? "Tracking" : "Return / hold 0 degrees");
        telemetry.addData("Turret alliance", blueAlliance ? "BLUE" : "RED");
        if (aim != null) {
            telemetry.addData("Turret center-zone hold", aim.centerZone);
            telemetry.addData("Turret target", "%s (%.2f, %.2f)", aim.away ? "Away" : "Audience", aim.targetX, aim.targetY);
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

    private void updateShooter() {


        double velocity = 0.0;
        if (gamepad1.right_trigger >= SHOOTER_TRIGGER_THRESHOLD) {
            velocity = 1360;

        } else if (gamepad1.left_trigger >= SHOOTER_TRIGGER_THRESHOLD) {
            velocity = -1620;
        }

        if (1280 > robot.shooter.getRightVelocityTicksPerSecond()){
            robot.blocker.block().schedule();
        }
        else{
            robot.blocker.allowFeed().schedule();
        }

        if (velocity != commandedVelocity) {
            commandedVelocity = velocity;
            Command command = velocity == 0.0
                    ? robot.shooter.stop()
                    : robot.shooter.setVelocityTicksPerSecond(velocity);
            command.schedule();
        }


    }

    private void updateIntake() {
        double power = 0.0;
        if (gamepad1.right_bumper) {
            power = 0.95;
        } else if (gamepad1.left_bumper) {
            power = -0.95;
        }
        if (power != intakePower) {
            intakePower = power;
            robot.intake.setSuck(power).schedule();
        }
    }

    private Command toggleBlocker() {
        blockerBlocked = !Boolean.TRUE.equals(blockerBlocked);
        return blockerBlocked ? robot.blocker.block() : robot.blocker.allowFeed();
    }

    private Command autoshoot() {
        return sequential(
                robot.shooter.setVelocityTicksPerSecond(1380),
                robot.intake.eat(),
                waitMs(2500),
                parallel(robot.intake.sleep(), robot.shooter.stop())
        );
    }
}
