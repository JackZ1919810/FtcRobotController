package org.firstinspires.ftc.teamcode.ivySample.Systems;

import com.pedropathing.ivy.Command;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import static com.pedropathing.ivy.commands.Commands.*;
public class Shooter {
    public static final double DEFAULT_RPM = 3000;
    static final double MAX_RPM = 6000;
    static final double TICKS_PER_REV = 28;      // 1:1 motor
    static final double RPM_TOLERANCE = 80;
    // hub velocity PIDF, tuned at 13.54 V (no voltage compensation here)
    static final double P = 0.11, I = 0.075, D = 0.0, F = 11.0;
    static final double BLOCKER_OPEN = 0.95, BLOCKER_CLOSED = 0.5;

    private final DcMotorEx flywheel;
    private final ServoImplEx blocker;
    private double targetRpm = 0;

    //Class constructor
    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "shooterR");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setVelocityPIDFCoefficients(P, I, D, F);

        blocker = hardwareMap.get(ServoImplEx.class, "blocker");
        blocker.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    //Methods
    public void setTargetRpm(double rpm){
        targetRpm = Math.max(0, Math.min(rpm, MAX_RPM));
        if (targetRpm == 0){
            flywheel.setMotorDisable();
        }
        else{
            flywheel.setMotorEnable();
            flywheel.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
        }
    }

    public double getTargetRpm(){
        return targetRpm;
    }

    public double getRpm(){
        return flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public boolean atSpeed(){
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) < RPM_TOLERANCE;
    }

    public void setBlocker(boolean open){
        blocker.setPosition(open ? BLOCKER_OPEN : BLOCKER_CLOSED);
    }

    //Commands

    /*turn on the shooter, end when at speed, the shooter will keep spinning
    because there is no .setExecute and .setEnd */
    public Command spinUp(double rpm){
        return Command.build()
                .setStart(() -> setTargetRpm(rpm))
                .setDone(this::atSpeed)
                .requiring(flywheel);
    }

    public Command spinDown(){
        return instant(() -> setTargetRpm(0)).requiring(flywheel);
    }

    //Set the blocker open, close when it ends
    public Command openBlocker(){
        return Command.build()
                .setStart(() -> setBlocker(true))
                .setEnd(endCondition -> setBlocker(false))
                .requiring(blocker);
    }

    public Command closeBlocker(){
        return instant(() -> setBlocker(false)).requiring(blocker);
    }
}
