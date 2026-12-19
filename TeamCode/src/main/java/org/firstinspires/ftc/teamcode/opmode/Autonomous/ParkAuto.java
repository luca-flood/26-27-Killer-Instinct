package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.AutonomousPose;
import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.RobotConstants.AutoConstants;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;

import dev.nextftc.robot.opmode.NextOpMode;

/**
 * Park-only autonomous. Starts in a corner and drives straight to the same park spot the main
 * auto uses (AutoConstants.PARK_1). Red is the blue route turned half a turn around the field
 * center, the same way AllianceAuto builds its red side. Like AllianceAuto, it saves its pose
 * for the next TeleOp to start from.
 */
public abstract class ParkAuto extends NextOpMode {
    private final boolean blueAlliance;
    private final KillerInstinctRobot robot;
    private final Follower follower;
    private final Pose start;
    private final Pose park;
    private Command routine;

    protected ParkAuto(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot);
        this.robot = robot;
        this.blueAlliance = blueAlliance;
        AutonomousPose.clear();
        PoseFactory poseFactory = PoseFactory.degrees();
        if (!blueAlliance) {
            // Half-turn alliance symmetry in our 144-inch Pedro coordinate frame.
            poseFactory = poseFactory.mirrorAroundPoint(72.0, 72.0);
        }
        start = AutoConstants.PARK_AUTO_START.in(poseFactory);
        park = AutoConstants.PARK_2_Left.in(poseFactory);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    private Path parkPath() {
        return Paths.line(start, park).linear(start, park);
    }

    @Override
    public void disabledPeriodic() {
        telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Start X / Y / heading", "%.2f / %.2f / %.1f deg",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Park X / Y / heading", "%.2f / %.2f / %.1f deg",
                park.x(), park.y(), Math.toDegrees(park.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        robot.turret.initializeForward(hardwareMap);
        AutonomousPose.save(follower.pose(), blueAlliance, robot.turret.clockwiseAngleDeg());
        routine = autoRoutine();
        routine.schedule();
    }


    public Command autoRoutine() {
        return sequential(
                follow(follower, parkPath()),
                robot.turret.goTo(0)
        );
    }

    @Override
    public void periodic() {
        follower.update();
        double turretDeg = robot.turret.clockwiseAngleDeg();
        AutonomousPose.save(follower.pose(), blueAlliance, turretDeg);
        telemetry.addData("Turret (deg CW)", "%.1f", turretDeg);
        telemetry.addData("Robot X / Y / heading", "%.2f / %.2f / %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Following path", follower.isBusy());
        telemetry.update();
    }

    @Override
    public void end() {
        if (routine != null) routine.cancel();
        follower.stop();
        robot.turret.stop();
        if (routine != null) {
            AutonomousPose.save(follower.pose(), blueAlliance, robot.turret.clockwiseAngleDeg());
        }
    }
}
