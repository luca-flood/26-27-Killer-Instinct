package org.firstinspires.ftc.teamcode.pedroMecanum;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.787680738554226);
        c.yPodOffset.set(3.4149980920506273);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2991424688745825);
                Controller secondaryTranslationalForward = Controller.proportional(0.11052514901517643);
                Controller primaryTranslationalLateral = Controller.proportional(0.4217559047643275);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15582753728508988);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012596692878075237));
                c.brake.set(Controller.proportionalFeedforward(0.010707188946363952));

                c.headingFeedback.set(Controller.proportional(3.4309864000714754));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.051695718759837375, 0.006141499236306565));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1220099444564911, 0.10026158989376242));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.313758780208607E-4, 9.338769006318253E-4));

                c.maxAchievableForwardVelocity.set(78.43400257173259);
                c.maxAchievableStrafeVelocity.set(61.902796592815925);
                c.naturalForwardDeceleration.set(55.4285512090836);
                c.naturalStrafeDeceleration.set(95.26694348128596);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }


}
