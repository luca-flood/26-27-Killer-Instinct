package org.firstinspires.ftc.teamcode.Mechanism;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.RobotConstants.TurretConstants;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.hardware.RobotController;

/** Only configured by turret-aware OpModes; other mechanisms retain their existing commands. */
public final class Turret implements Mechanism {
    private DcMotorEx motor;
    private Controller controller;
    private TurretKinematics.Aim aim;
    private String fault = "";
    private String trackingFault = "";
    private double targetTicks;
    private double power;
    private double positionOffsetTicks;
    private boolean holdingCommandTarget;

    public void initializeForward(HardwareMap hardwareMap) {
        initializeAt(hardwareMap, 0.0);
    }

    public static boolean canInitializeAt(double clockwiseDegrees) {
        double ticks = clockwiseToTicks(clockwiseDegrees);
        return ticks >= TurretConstants.MIN_PHYSICAL_TICKS && ticks <= TurretConstants.MAX_PHYSICAL_TICKS;
    }

    /** Reset the encoder at the measured clockwise angle without commanding a turn. */
    public void initializeAt(HardwareMap hardwareMap, double clockwiseDegrees) {
        validateAngle(clockwiseDegrees);
        if (!canInitializeAt(clockwiseDegrees)) {
            throw new IllegalArgumentException("Initial turret angle is outside measured physical travel");
        }
        stop();
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        motor.setPower(0);
        motor.setDirection(DcMotor.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        controller = Controller.pid(TurretConstants.KP, TurretConstants.KI, TurretConstants.KD)
                .plus(Controller.proportionalFeedforward(TurretConstants.KF));
        fault = "";
        trackingFault = "";
        aim = null;
        // The hardware encoder is zeroed, but its logical angle is the supplied initial angle.
        positionOffsetTicks = clockwiseToTicks(clockwiseDegrees);
        targetTicks = positionOffsetTicks;
    }

    /** Establish the current physical angle without moving. Positive degrees are clockwise. */
    public Command init(double clockwiseDegrees) {
        validateAngle(clockwiseDegrees);
        return instant(() -> initializeAt(RobotController.hardwareMap(), clockwiseDegrees));
    }

    /** Move to a clockwise-positive angle clamped to soft travel; finish within 2 ticks and hold. */
    public Command goTo(double clockwiseDegrees) {
        validateAngle(clockwiseDegrees);
        return Command.build()
                .requiring(this)
                .setStart(() -> {
                    if (motor == null) throw new IllegalStateException("Call turret.init(angle) before goTo(angle)");
                    trackingFault = "";
                    aim = null;
                    targetTicks = TurretKinematics.clampTicks(clockwiseToTicks(clockwiseDegrees));
                    holdingCommandTarget = true;
                })
                .setDone(() -> motor != null && fault.isEmpty()
                        && Math.abs(targetTicks - currentTicks()) <= 2.0)
                .setEnd(reason -> {
                    if (reason != EndCondition.NATURALLY) stop();
                });
    }

    @Override
    public void periodic() {
        if (holdingCommandTarget) applyTarget();
    }

    private static double clockwiseToTicks(double degrees) {
        return -degrees * TurretConstants.TICKS_PER_REV / 360.0
                * TurretConstants.ENCODER_TICKS_PER_CCW_TICK;
    }

    private static void validateAngle(double degrees) {
        if (!Double.isFinite(degrees)) {
            throw new IllegalArgumentException("Turret angle must be finite");
        }
    }

    private double currentTicks() { return motor.getCurrentPosition() + positionOffsetTicks; }

    public void aimAt(Pose pose, boolean blueAlliance) {
        aimAtMoving(pose, blueAlliance, Velocity.zero(), 0.0);
    }

    public void aimAtMoving(Pose pose, boolean blueAlliance, Velocity velocity, double flightSeconds) {
        holdingCommandTarget = false;
        if (motor == null || !fault.isEmpty()) { stop(); return; }
        try {
            trackAim(TurretKinematics.solveMoving(pose.x(), pose.y(), pose.heading(), blueAlliance,
                    velocity.vx, velocity.vy, velocity.omega, flightSeconds));
        } catch (RuntimeException exception) {
            trackingFault = exception.toString();
            stop();
        }
    }

    /** Tracks a fixed field point, including when the robot is in the center zone. */
    public void aimAtFieldPoint(Pose pose, double targetX, double targetY) {
        holdingCommandTarget = false;
        if (motor == null || !fault.isEmpty()) { stop(); return; }
        try {
            trackAim(TurretKinematics.solveFieldPoint(pose, targetX, targetY));
        } catch (RuntimeException exception) {
            trackingFault = exception.toString();
            stop();
        }
    }

    private void trackAim(TurretKinematics.Aim newAim) {
        aim = newAim;
        trackingFault = "";
        targetTicks = Math.toDegrees(aim.limitedRad) * TurretConstants.TICKS_PER_REV / 360.0
                * TurretConstants.ENCODER_TICKS_PER_CCW_TICK;
        applyTarget();
    }

    public void holdForward() {
        holdingCommandTarget = false;
        trackingFault = "";
        aim = null;
        targetTicks = 0.0;
        applyTarget();
    }

    private void applyTarget() {
        if (motor == null || !fault.isEmpty()) { stop(); return; }
        try {
            double current = currentTicks();
            // Crossing a soft limit must never latch off inward recovery or return-to-zero.
            targetTicks = TurretKinematics.clampTicks(targetTicks);
            double error = targetTicks - current;
            double friction = Math.abs(error) <= 2.0 ? 0.0 : Math.signum(error);
            double output = controller.calculate(friction, error);
            if (!Double.isFinite(output)) { disable("Invalid turret controller output"); return; }
            power = Range.clip(output, -1.0, 1.0);
            if ((current >= TurretConstants.MAX_TARGET_TICKS && power > 0)
                    || (current <= TurretConstants.MIN_TARGET_TICKS && power < 0)) power = 0;
            motor.setPower(power);
        } catch (RuntimeException exception) {
            disable(exception.toString());
        }
    }

    public void disable(String reason) { fault = reason; stop(); }
    public void stop() { holdingCommandTarget = false; power = 0; if (motor != null) motor.setPower(0); }
    public String fault() { return fault.isEmpty() ? trackingFault : fault; }
    public TurretKinematics.Aim aim() { return aim; }
    public double targetTicks() { return targetTicks; }
    public double power() { return power; }
    public double angleDeg() {
        return motor == null ? 0 : currentTicks() * 360.0 / TurretConstants.TICKS_PER_REV
                / TurretConstants.ENCODER_TICKS_PER_CCW_TICK;
    }

    public double clockwiseAngleDeg() { return -angleDeg(); }

    public double getPos() {
        return motor.getCurrentPosition();
    }
}
