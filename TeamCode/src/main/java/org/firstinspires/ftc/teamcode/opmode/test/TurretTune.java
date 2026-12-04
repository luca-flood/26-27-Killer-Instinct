package org.firstinspires.ftc.teamcode.opmode.test;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.controllers.Controller;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.KillerInstinctRobot;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/** Position PID in encoder ticks; F is signed static-friction compensation. */
@NextTeleop(name = "Turret Tuning", group = "Tests")
public final class TurretTune extends NextOpMode {
    private static final double MAX_POWER = 1.0;
    private static final int MIN_TICKS = -400;
    private static final int MAX_TICKS = 400;
    private static final int TARGET_STEP = 25;
    private static final double TOLERANCE_TICKS = 2.0;
    // Informational conversion only: stock 19.2 motor gearbox and 2.75 turret reduction.
    private static final double ASSUMED_TICKS_PER_TURRET_REV =
            (1.0 + 46.0 / 17.0) * (1.0 + 46.0 / 11.0) * 28.0 * 2.75;

    private final DcMotorEx turret;
    private double kP = 0.014;
    private double kI;
    private double kD = 0.0;
    private double kF = 0.065;
    private int targetTicks;
    private boolean enabled;
    private String fault = "";
    private Controller controller;
    private long lastLoop;

    public TurretTune(KillerInstinctRobot robot) {
        super(robot);
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setPower(0.0);
        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rebuildController();
    }

    private void rebuildController() {
        controller = Controller.pid(kP, kI, kD)
                .plus(Controller.proportionalFeedforward(kF));
    }

    private void changeGain(int index, double amount) {
        switch (index) {
            case 0: kP = Math.max(0, kP + amount); break;
            case 1: kI = Math.max(0, kI + amount); break;
            case 2: kD = Math.max(0, kD + amount); break;
            case 3: kF = Range.clip(kF + amount, 0, MAX_POWER); break;
            default: throw new IllegalArgumentException("Unknown gain");
        }
        rebuildController();
    }

    @Override
    public void disabledPeriodic() {
        turret.setPower(0.0);
        telemetry.addLine("INIT position is zero. Do not move turret after INIT.");
        telemetry.addData("Encoder ticks", turret.getCurrentPosition());
        telemetry.addData("Test limits ticks", "%d to %d", MIN_TICKS, MAX_TICKS);
        telemetry.update();
    }

    @Override
    public void start() {
        enabled = false;
        lastLoop = System.nanoTime();
        CommandGamepad pad = new CommandGamepad(gamepad1);
        pad.a().onTrue(instant(() -> {
            if (fault.isEmpty()) {
                rebuildController();
                enabled = true;
            }
        }));
        pad.b().onTrue(instant(() -> {
            enabled = false;
            turret.setPower(0.0);
            rebuildController();
        }));
        pad.rightBumper().onTrue(instant(() -> targetTicks = Math.min(MAX_TICKS, targetTicks + TARGET_STEP)));
        pad.leftBumper().onTrue(instant(() -> targetTicks = Math.max(MIN_TICKS, targetTicks - TARGET_STEP)));
        pad.dpadRight().onTrue(instant(() -> changeGain(0, 0.001)));
        pad.dpadLeft().onTrue(instant(() -> changeGain(0, -0.001)));
        pad.dpadUp().onTrue(instant(() -> changeGain(2, 0.00001)));
        pad.dpadDown().onTrue(instant(() -> changeGain(2, -0.00001)));
        pad.y().onTrue(instant(() -> changeGain(1, 0.000001)));
        pad.x().onTrue(instant(() -> changeGain(1, -0.000001)));
        pad.rightTrigger().isOver(0.1).onTrue(instant(() -> changeGain(3, 0.005)));
        pad.leftTrigger().isOver(0.1).onTrue(instant(() -> changeGain(3, -0.005)));
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double loopMs = (now - lastLoop) / 1e6;
        lastLoop = now;
        int position = turret.getCurrentPosition();
        double error = targetTicks - position;
        double power = 0.0;
        if (position < MIN_TICKS || position > MAX_TICKS) {
            fault = "Travel limit exceeded: STOP, check alignment and encoder direction, then INIT again";
        }
        if (!fault.isEmpty()) enabled = false;
        if (enabled) {
            double frictionSign = Math.abs(error) <= TOLERANCE_TICKS ? 0.0 : Math.signum(error);
            double output = controller.calculate(frictionSign, error);
            if (Double.isFinite(output)) {
                power = Range.clip(output, -MAX_POWER, MAX_POWER);
                if ((position <= MIN_TICKS && power < 0) || (position >= MAX_TICKS && power > 0)) power = 0;
            } else {
                enabled = false;
                fault = "Non-finite controller output: STOP and INIT again";
            }
        }
        turret.setPower(power);
        telemetry.addData("PID enabled", enabled);
        telemetry.addData("P / I / D / F", "%.6f / %.6f / %.6f / %.4f", kP, kI, kD, kF);
        telemetry.addData("Target / position / error ticks", "%d / %d / %.1f", targetTicks, position, error);
        telemetry.addData("Approx turret angle deg (assumed stock gearing)", position * 360.0 / ASSUMED_TICKS_PER_TURRET_REV);
        telemetry.addData("Power / max", "%.3f / %.2f", power, MAX_POWER);
        telemetry.addData("Velocity ticks/s", turret.getVelocity());
        telemetry.addData("Loop ms", loopMs);
        telemetry.addData("Fault", fault.isEmpty() ? "none" : fault);
        telemetry.update();
    }

    @Override
    public void end() {
        enabled = false;
        turret.setPower(0.0);
    }
}
