package org.firstinspires.ftc.teamcode.workshop;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

/** Flywheel ("shooterR") + blocker servo ("blocker"). Numbers copied from our SubsystemConstants. */
public class Shooter {
    public static final double DEFAULT_RPM = 3000;
    static final double TICKS_PER_REV = 28;        // 1:1 motor
    static final double RPM_TOLERANCE = 80;
    // hub velocity PIDF, tuned at 13.54 V (no voltage compensation here)
    static final double P = 0.11, I = 0.075, D = 0.0, F = 11.0;
    static final double BLOCKER_OPEN = 0.95, BLOCKER_CLOSED = 0.5;

    private final DcMotorEx flywheel;
    private final ServoImplEx blocker;
    private double targetRpm = 0;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "shooterR");
        blocker = hardwareMap.get(ServoImplEx.class, "blocker");
        blocker.setPwmRange(new PwmControl.PwmRange(500, 2500));   // Axon
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setVelocityPIDFCoefficients(P, I, D, F);
    }

    // ----- Plain methods -----
    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
        if (rpm <= 0) {
            flywheel.setMotorDisable();   // coast to a stop, like our real ShooterSubsystem
        } else {
            flywheel.setMotorEnable();
            flywheel.setVelocity(rpm * TICKS_PER_REV / 60.0);   // ticks per second
        }
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        return flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) < RPM_TOLERANCE;
    }

    public void setBlocker(boolean open) {
        blocker.setPosition(open ? BLOCKER_OPEN : BLOCKER_CLOSED);
    }

    // ----- Commands (given) -----
    public Command spinDown() {
        return instant(() -> setTargetRpm(0)).requiring(this);
    }

    public Command openBlocker() {
        return instant(() -> setBlocker(true)).requiring(this);
    }

    public Command closeBlocker() {
        return instant(() -> setBlocker(false)).requiring(this);
    }


    /** Answer 4: sets the target speed, then finishes once the flywheel is at speed. */
    public Command spinUp(double rpm) {
        return Command.build()
                .setStart(() -> setTargetRpm(rpm))
                .setDone(this::atSpeed)
                .requiring(this);
    }

    /** Answer 5: lets one ball through: open, wait, close, wait. */
    public Command feedOne() {
        return sequential(
                openBlocker(),
                waitMs(250),     // starting guess: tune on the robot
                closeBlocker(),
                waitMs(300)
        );
    }
}
