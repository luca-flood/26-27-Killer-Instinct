package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

/**
 * Shared multi-mechanism commands. Anything that coordinates more than one
 * mechanism (shooter + intake + blocker, etc.) belongs here so autos and
 * teleop reuse it instead of each keeping a private copy.
 *
 * Single-mechanism commands stay on their own Mechanism class.
 */
public final class RobotCommands {
    private RobotCommands() {}

    // ---------------------------------------------------------------- shooting

    /**
     * Spin up, wait, feed with the intake, then shut the shooter and intake down.
     * Does not touch the blocker.
     *
     * @param ticksPerSecond flywheel target velocity
     * @param spinUpMs       time to wait for the flywheel before feeding (0 to skip)
     * @param feedMs         how long to keep feeding
     */
    public static Command shoot(KillerInstinctRobot robot, double ticksPerSecond,
                                long spinUpMs, long feedMs) {
        return sequential(
                robot.shooter.setVelocityTicksPerSecond(ticksPerSecond),
                delay(spinUpMs),
                robot.intake.eat(),
                waitMs(feedMs),
                stopShooting(robot)
        );
    }

    /**
     * Same as {@link #shoot} but opens the blocker before spinning up and
     * closes it again at the end.
     */
    public static Command shootGated(KillerInstinctRobot robot, double ticksPerSecond,
                                     long spinUpMs, long feedMs) {
        return sequential(
                robot.shooter.setVelocityTicksPerSecond(ticksPerSecond),
                robot.blocker.allowFeed(),
                delay(spinUpMs),
                robot.intake.eat(),
                waitMs(feedMs),
                stowAll(robot)
        );
    }

    // ---------------------------------------------------------------- shutdown

    /** Stops the shooter and intake together. */
    public static Command stopShooting(KillerInstinctRobot robot) {
        return parallel(robot.intake.sleep(), robot.shooter.stop());
    }

    /** Stops the shooter and intake and closes the blocker. */
    public static Command stowAll(KillerInstinctRobot robot) {
        return parallel(robot.intake.sleep(), robot.shooter.stop(), robot.blocker.block());
    }

    // ----------------------------------------------------------------- helpers

    /** A wait that collapses to a no-op when the duration is zero. */
    private static Command delay(long ms) {
        return ms > 0 ? waitMs(ms) : instant(() -> { });
    }
}
