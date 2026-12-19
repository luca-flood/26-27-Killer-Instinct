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
import org.firstinspires.ftc.teamcode.RobotConstants.AutoConstants;
import org.firstinspires.ftc.teamcode.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.pedroMecanum.Constants;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import dev.nextftc.robot.opmode.NextOpMode;

public abstract class AllianceAuto extends NextOpMode {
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

    // Poses for this alliance, built from RobotConstants.AutoConstants.
    private final Pose start;
    private final Pose intakePassEnd;
    private final Pose intakePassReturn;
    private final Pose secondScoringStart;
    private final Pose secondScoringControl1;
    private final Pose secondScoringControl2;
    private final Pose secondScoringControl3;
    private final Pose secondScoring;
    private final Pose park1Start;
    private final Pose park1Control1;
    private final Pose park1Control2;
    private final Pose park1;
    private final Pose park2Start;
    private final Pose park2Control1;
    private final Pose park2;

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
        start = AutoConstants.START.in(poseFactory);
        intakePassEnd = AutoConstants.INTAKE_PASS_END.in(poseFactory);
        intakePassReturn = AutoConstants.INTAKE_PASS_RETURN.in(poseFactory);
        secondScoringStart = AutoConstants.SECOND_SCORING_START.in(poseFactory);
        secondScoringControl1 = AutoConstants.SECOND_SCORING_CONTROL_1.in(poseFactory);
        secondScoringControl2 = AutoConstants.SECOND_SCORING_CONTROL_2.in(poseFactory);
        secondScoringControl3 = AutoConstants.SECOND_SCORING_CONTROL_3.in(poseFactory);
        secondScoring = AutoConstants.SECOND_SCORING.in(poseFactory);
        park1Start = AutoConstants.PARK_1_START.in(poseFactory);
        park1Control1 = AutoConstants.PARK_1_CONTROL_1.in(poseFactory);
        park1Control2 = AutoConstants.PARK_1_CONTROL_2.in(poseFactory);
        park1 = AutoConstants.PARK_1.in(poseFactory);
        park2Start = AutoConstants.PARK_2_START.in(poseFactory);
        park2Control1 = AutoConstants.PARK_2_CONTROL_1.in(poseFactory);
        park2 = AutoConstants.PARK_2.in(poseFactory);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        robot.limelight.configure(hardwareMap, limelightPipeline);
    }

    public Command autoRoutine() {
        return sequential(
                robot.blocker.allowFeed(),
                autoshoot(),
                robot.intake.eat(),
                follow(follower, intakePass()),
                waitMs(1000),
                robot.intake.eat(),
                follow(follower, intakeReturn()),
                robot.intake.sleep(),
                waitMs(1000),
                afterPath2(),
                robot.turret.goTo(0)
        );
    }

    // Replace zero-duration placeholders with mechanism commands or sequential/parallel groups.
    private Command autoshoot() {
        return sequential(
                RobotCommands.shootGated(robot, AutoConstants.SHOOT_TICKS_PER_SEC,
                        AutoConstants.SHOOT_SPIN_UP_MS, AutoConstants.SHOOT_FEED_MS),
                waitMs(AutoConstants.POST_SHOT_DETECTION_DELAY_MS)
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
            waitMs(AutoConstants.SCORING_OBSERVATION_WINDOW_MS),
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
                    autoshoot(),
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



    public Path intakePass() {
        return Paths.line(start, intakePassEnd).constant(intakePassEnd).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path intakeReturn() {
        return Paths.line(intakePassEnd, intakePassReturn).constant(intakePassReturn).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path secondScoring() {
        return Paths.curve(secondScoringStart, secondScoringControl1, secondScoringControl2, secondScoringControl3, secondScoring)
                .linear(secondScoringStart, secondScoring);
    }

    public Path park2() {
        return Paths.curve(park2Start, park2Control1, park2).linear(park2Start, park2);
    }

    public Path park1(){
        return Paths.curve(secondScoringStart, park1Control1, park1Control2, park1).linear(park1Start, park1);
    }

    @Override
    public void disabledPeriodic() {
        telemetry.addData("Start X / Y / heading", "%.4f / %.4f / %.1f deg", start.x(), start.y(), Math.toDegrees(start.heading()));
        showTagTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        robot.turret.initializeAt(hardwareMap, 90);
        AutonomousPose.save(follower.pose(), blueAlliance, robot.turret.clockwiseAngleDeg());
        robot.limelight.start();
        routine = autoRoutine();
        robot.blocker.allowFeed().schedule();
        routine.schedule();
    }

    @Override
    public void periodic() {
        follower.update();
        double turretDeg = robot.turret.clockwiseAngleDeg();
        AutonomousPose.save(follower.pose(), blueAlliance, turretDeg);
        telemetry.addData("Turret (deg CW)", "%.1f", turretDeg);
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
        if (routine != null) {
            AutonomousPose.save(follower.pose(), blueAlliance, robot.turret.clockwiseAngleDeg());
        }
    }
}
