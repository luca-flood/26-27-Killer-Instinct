package org.firstinspires.ftc.teamcode.Mechanism;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.Range;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public final class intakeSubsystem implements Mechanism {
    private final NextMotor intake = new NextMotor("intake");

    public Command eat() {
        return setSuck(1.00);
    }
    public final Command sleep() {
        return setSuck(0.0);
    }

    public Command keep(){return setSuck(0.1);}

    public intakeSubsystem() {
        intake.setDirection(NextMotor.Direction.FORWARD);
    }

    public Command setSuck(double power) {
        return instant(() -> intake.setThrottle(Range.clip(power, -1.0, 1.0)));
    }



}
