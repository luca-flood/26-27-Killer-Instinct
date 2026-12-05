package org.firstinspires.ftc.teamcode.opmode.TeleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.firstinspires.ftc.teamcode.KillerInstinctRobot;
import org.firstinspires.ftc.teamcode.Mechanism.Turret;
import org.firstinspires.ftc.teamcode.Mechanism.TurretKinematics;
import dev.nextftc.robot.opmode.NextTeleop;

/** Blue controls with experimental, constant-flight-time turret compensation only. */
@Configurable
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@NextTeleop(name = "Shoot on the Move", group = "Tests")
public final class ShootOnTheMove extends fullTestNextFTC {
    // Provisional estimate, not measured. Set zero to compare uncompensated tracking.
    public static volatile double flightTimeSeconds = 0.25;

    public ShootOnTheMove(KillerInstinctRobot robot) {
        super(robot, true);
    }

    @Override
    protected void aimTurret(Turret turret, Pose pose, Velocity velocity, boolean blue) {
        double flightTime = flightTimeSeconds;
        turret.aimAtMoving(pose, blue, velocity, flightTime);
        telemetry.addData("Flight time estimate seconds", flightTime);
        telemetry.addData("Field velocity X / Y / turn", "%.2f / %.2f in/s / %.2f rad/s",
                velocity.vx, velocity.vy, velocity.omega);
        TurretKinematics.Aim aim = turret.aim();
        if (aim != null) {
            telemetry.addData("Compensated aim X / Y", "%.2f / %.2f", aim.aimX, aim.aimY);
            telemetry.addData("Velocity aim shift X / Y inches", "%.2f / %.2f",
                    aim.aimX - aim.targetX, aim.aimY - aim.targetY);
        }
    }
}
