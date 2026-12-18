package org.firstinspires.ftc.teamcode.opmode.Autonomous;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import dev.nextftc.robot.opmode.NextOpMode;

public abstract class AllianceAuto extends NextOpMode {
    private static final long POST_SHOT_DETECTION_DELAY_MS = 750;
    private static final long SCORING_OBSERVATION_WINDOW_MS = 750;
    private final int limelightPipeline;
    private final boolean blueAlliance;
    private final KillerInstinctRobot robot;
    private final Follower follower;
    private Command routine;
    private boolean observingScoring;
    private boolean sawScoringFrame;
    private boolean sawScoringTag;
    private long scoringWindowStartedAt;
    private List<Integer> decisionTagIds = Collections.emptyList();
    private String scoringDecision = "Waiting until after path 2";

    private final Pose start;
    private final Pose path1;
    private final Pose point2;
    private final Pose point3Start;
    private final Pose point3;
    private final Pose point3Control1;
    private final Pose point3Control2;
    private final Pose point3Control3;
    private final Pose path5Start;
    private final Pose path5;
    private final Pose path5Control1;
    private final Pose path4Start;
    private final Pose path4;
    private final Pose path4Control1;
    private final Pose path4Control2;

    protected AllianceAuto(KillerInstinctRobot robot, boolean blueAlliance) {
        super(robot);
        this.robot = robot;
        this.blueAlliance = blueAlliance;
        AutonomousPose.clear();
        limelightPipeline = blueAlliance ? 3 : 4;
        PoseFactory poseFactory = PoseFactory.degrees();
        if (!blueAlliance) {
            // Half-turn alliance symmetry in our existing 144-inch Pedro coordinate frame.
            poseFactory = poseFactory.mirrorAroundPoint(72.0, 72.0);
        }
        start = poseFactory.of(82.5, 136, 0);
        path1 = poseFactory.of(131, 136, 0);
        point2 = poseFactory.of(82.5, 136, 0);
        point3Start = poseFactory.of(82.5, 136, 0);
        point3 = poseFactory.of(81, 4, 90);
        point3Control1 = poseFactory.of(141.5, 121.3866, 0);
        point3Control2 = poseFactory.of(122.02, 13.91, 0);
        point3Control3 = poseFactory.of(108.7882, 32.9285, 0);
        path5Start = poseFactory.of(81, 9, 90);
        path5 = poseFactory.of(139, 32, 180);
        path5Control1 = poseFactory.of(107.8914, 44.184, 0);
        path4Start = poseFactory.of(83.4527, 131.9009, 0);
        path4 = poseFactory.of(139, 32, 180);
        path4Control1 = poseFactory.of(139.75, 80.6019, 0);
        path4Control2 = poseFactory.of(109.5623, 42.3533, 0);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        robot.limelight.configure(hardwareMap, limelightPipeline);
    }

    public Command autoRoutine() {
        return sequential(
                robot.turret.init(90),
                robot.blocker.allowFeed(),
                autoshoot(),
                robot.intake.eat(),
                follow(follower, path1()),
                waitMs(1000),
                robot.intake.eat(),
                follow(follower, path2()),
                robot.intake.sleep(),
                waitMs(1000),
                afterPath2(),
                robot.turret.goTo(0)
        );
    }

    // Replace zero-duration placeholders with mechanism commands or sequential/parallel groups.
    private Command autoshoot() {
        return sequential(

                robot.shooter.setVelocityTicksPerSecond(1380),
                robot.blocker.allowFeed(),
                waitMs(1500),
                robot.intake.eat(),
                waitMs(2500),
                parallel(robot.intake.sleep(), robot.shooter.stop(), robot.blocker.block()),
                waitMs(POST_SHOT_DETECTION_DELAY_MS)
        );
    }


    public Command afterPath2() {
        return sequential(
            instant(() -> {
                sawScoringFrame = false;
                sawScoringTag = false;
                decisionTagIds = Collections.emptyList();
                scoringWindowStartedAt = System.nanoTime();
                observingScoring = true;
                scoringDecision = "Watching for alliance-eligible AprilTags after path 2";
            }),
            waitMs(SCORING_OBSERVATION_WINDOW_MS),
            lazy(this::selectScoringAction)
        );
    }

    private Command selectScoringAction() {
        sampleScoringObservation();
        observingScoring = false;
        if (sawScoringTag) {
            scoringDecision = "Tag seen: NOT TIPPED - shoot again, then park1";
            return sequential(autoshoot(), follow(follower, park1()));
        }
        if (!sawScoringFrame || !robot.limelight.hasBlueScoringObservation()) {
            scoringDecision = "Camera data unavailable: park1 without another shot";
            return sequential(
                    follow(follower, park1()),
                            robot.turret.goTo(0)
            );
        }
        scoringDecision = "No tag during observation: secondScoring, shoot, then park2";
        return sequential(
                follow(follower, secondScoring()),
                robot.turret.goTo(15),
                robot.blocker.allowFeed(),
                autoshoot(),
                follow(follower, park2()),
                robot.turret.goTo(0));
    }

    private void sampleScoringObservation() {
        if (!observingScoring || robot.limelight.detectionFrameSeenAtNanos() < scoringWindowStartedAt) return;
        sawScoringFrame = true;
        List<Integer> ids = new ArrayList<>();
        ids.addAll(robot.limelight.scoringTagIds(blueAlliance));
        if (!ids.isEmpty()) {
            sawScoringTag = true;
            decisionTagIds = ids;
        }
    }



    public Path path1() {
        return Paths.line(start, path1).constant(path1).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path secondScoring() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3Control3, point3).linear(point3Start, point3);
    }

    public Path park2() {
        return Paths.curve(path5Start, path5Control1, path5).linear(path5Start, path5);
    }

    public Path park1(){
        return Paths.curve(point3Start, path4Control1, path4Control2, path4).linear(path4Start, path4);
    }

    @Override
    public void disabledPeriodic() {
        telemetry.addData("Start X / Y / heading", "%.4f / %.4f / %.1f deg", start.x(), start.y(), Math.toDegrees(start.heading()));
        showTagTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        AutonomousPose.save(follower.pose(), blueAlliance);
        robot.limelight.start();
        routine = autoRoutine();
        robot.blocker.allowFeed().schedule();
        routine.schedule();
    }

    @Override
    public void periodic() {
        follower.update();
        AutonomousPose.save(follower.pose(), blueAlliance);
        showTagTelemetry();
        telemetry.addData("Robot X / Y / heading", "%.2f / %.2f / %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Following path", follower.isBusy());
        telemetry.addData("Scoring observation valid", robot.limelight.hasBlueScoringObservation());
        telemetry.addData("Scoring check", !robot.limelight.scoringTagIds(blueAlliance).isEmpty());
        if (follower.currentPath() != null) {
            telemetry.addData("Path index", follower.pathIndex());
            telemetry.addData("Distance remaining", follower.distanceToEndpoint());
        }
        telemetry.update();
    }

    private void showTagTelemetry() {
        sampleScoringObservation();
        telemetry.addData("Limelight current tag IDs", robot.limelight.detectedTagIds());
        telemetry.addData("Limelight fresh frame", robot.limelight.hasBlueScoringObservation());
        telemetry.addData("Alliance / pipeline", "%s / %d", blueAlliance ? "BLUE" : "RED", limelightPipeline);
        telemetry.addData("Eligible scoring IDs NOW", robot.limelight.scoringTagIds(blueAlliance));
        telemetry.addData("Decision window active", observingScoring);
        telemetry.addData("Tag seen during decision window", sawScoringTag);
        telemetry.addData("Decision tag IDs", decisionTagIds);
        telemetry.addData("After-path-2 decision", scoringDecision);
    }

    @Override
    public void end() {
        robot.limelight.close();
        if (routine != null) routine.cancel();
        follower.stop();
        robot.shooter.stop().start();
        robot.intake.sleep().start();
        robot.turret.stop();
    }
}
