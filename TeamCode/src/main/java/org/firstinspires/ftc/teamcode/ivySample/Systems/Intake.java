package org.firstinspires.ftc.teamcode.ivySample.Systems;

import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.commands.Commands.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    public static final double COLLECT_POWER = 1.0;
    public static final double FEED_POWER = 0.5;       // into the shooter
    public static final double OUTTAKE_POWER = -0.6;

    private final DcMotorEx left, right;

    //class constructor
    public Intake(HardwareMap hardwareMap){
        left = hardwareMap.get(DcMotorEx.class, "intakeL");
        right = hardwareMap.get(DcMotorEx.class, "intakeR");
        left.setDirection(DcMotorSimple.Direction.REVERSE);
        right.setDirection(DcMotorSimple.Direction.FORWARD);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    //method
    public void setPower(double leftPower, double rightPower){
        left.setPower(leftPower);
        right.setPower(rightPower);
    }

    //commands
    public Command run(double leftPower, double rightPower){
        return Command.build()
                .setExecute(() -> setPower(leftPower, rightPower))
                .setEnd(endCondition -> setPower(0,0))
                .requiring(this);
    }

    public Command collect(){
        return run(COLLECT_POWER, 0); //left motor only
    }

    public Command feed(){
        return run(FEED_POWER, FEED_POWER);
    }

    public Command outtake(){
        return run(OUTTAKE_POWER, OUTTAKE_POWER);
    }

    public Command stop(){
        return instant(() -> setPower(0,0)).requiring(this);
    }

}
