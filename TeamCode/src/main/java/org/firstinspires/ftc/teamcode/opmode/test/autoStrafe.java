package org.firstinspires.ftc.teamcode.opmode.test;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextAutonomous(name = "Strafe Auto Test", group = "Autonomous")

public class autoStrafe extends NextOpMode {

    private final KillerInstinctRobot robot;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.5, 7, 90);
    private final Pose end = poseFactory.of(67, 7, 90);

    Follower follower;

    public autoStrafe(KillerInstinctRobot robot) {
        super(robot);
        this.robot = robot;
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        // The scheduler doesn't tick during INIT.
    }

    @Override
    public void start() {
        follow(follower, path1()).schedule();
    }

    @Override
    public void periodic() {
        follower.update();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
    }

    public Path path1() {
        return Paths.line(start, end).linear(start, end);
    }
}
