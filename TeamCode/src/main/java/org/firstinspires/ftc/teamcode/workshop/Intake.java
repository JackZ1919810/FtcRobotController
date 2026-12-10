package org.firstinspires.ftc.teamcode.workshop;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static com.pedropathing.ivy.commands.Commands.*;

/** Intake motors intakeL + intakeR. Collect: left motor only. Feed and outtake: both. */
public class Intake {
    public static final double COLLECT_POWER = 1.0;
    public static final double FEED_POWER = 0.5;       // into the shooter
    public static final double OUTTAKE_POWER = -0.6;

    private final DcMotorEx motorL, motorR;

    public Intake(HardwareMap hardwareMap) {
        motorL = hardwareMap.get(DcMotorEx.class, "intakeL");
        motorR = hardwareMap.get(DcMotorEx.class, "intakeR");
        motorL.setDirection(DcMotorSimple.Direction.REVERSE);
        motorR.setDirection(DcMotorSimple.Direction.FORWARD);
        motorL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // ----- Plain methods: do it right now. Commands call them. -----
    public void setPower(double leftPower, double rightPower) {
        motorL.setPower(leftPower);
        motorR.setPower(rightPower);
    }

    public void setPower(double power) {
        setPower(power, power);
    }

    // ----- Commands: every call returns a NEW command -----

    // Given. They use your run() from TODO 2, so they show errors until it exists.
    /** Both motors at `power`: feed and outtake. */
    public Command run(double power) {
        return run(power, power);
    }

    /** Normal intake: left motor only. */
    public Command collect() {
        return run(COLLECT_POWER, 0);
    }

    // TODO 1: stop() -> sets the power to 0 once and finishes right away. Require this intake.
    // TODO 2: run(double leftPower, double rightPower) -> keeps the motors at these powers until
    //         something interrupts it, then sets the power to 0. Hint: which part sets power?
    //         Which part stops it? Does it need setDone?
    // TODO 3: unjam() -> runs both motors at OUTTAKE_POWER for 150 ms, then stops. Hint: race.
}
