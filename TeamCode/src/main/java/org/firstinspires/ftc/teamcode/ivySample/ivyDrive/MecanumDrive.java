package org.firstinspires.ftc.teamcode.ivySample.ivyDrive;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

import static com.pedropathing.ivy.commands.Commands.*;

/** Mecanum drive "frontLeft", "frontRight", "backLeft", "backRight". Robot-centric. */
public class MecanumDrive {
    private final DcMotorEx frontLeft, frontRight, backLeft, backRight;

    public MecanumDrive(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        // Usual for goBILDA mecanum. On blocks, push the left stick forward
        // and flip any wheel that spins backward.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx motor : new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    // ----- Plain method: does it right now. Commands call it. -----

    /** forward, strafe (right +), turn (clockwise +), each -1 to 1. */
    public void drive(double forward, double strafe, double turn) {
        // Scale so no wheel goes past 1 and the direction stays the same.
        double max = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
        frontLeft.setPower((forward + strafe + turn) / max);
        backLeft.setPower((forward - strafe + turn) / max);
        frontRight.setPower((forward - strafe - turn) / max);
        backRight.setPower((forward + strafe - turn) / max);
    }

    // ----- Commands -----

    /** TeleOp: reads the sticks every loop, forever. Pauses, not ends, when another drive command takes over. */
    public Command teleopDrive(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn) {
        return Command.build()
                .setExecute(() -> drive(forward.getAsDouble(), strafe.getAsDouble(), turn.getAsDouble()))
                .setEnd(endCondition -> drive(0, 0, 0))
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }

    /** Fixed powers for `ms` milliseconds, then stop. For auto and D-pad nudges. */
    public Command driveFor(double forward, double strafe, double turn, double ms) {
        return Command.build()
                .setExecute(() -> drive(forward, strafe, turn))
                .setEnd(endCondition -> drive(0, 0, 0))
                .requiring(this)
                .raceWith(waitMs(ms));
    }
}
