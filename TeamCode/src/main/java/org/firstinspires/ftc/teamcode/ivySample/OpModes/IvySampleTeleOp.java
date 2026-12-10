package org.firstinspires.ftc.teamcode.ivySample.OpModes;

import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.commands.Commands.*;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.ivySample.Systems.Intake;
import org.firstinspires.ftc.teamcode.ivySample.Commands.Routines;
import org.firstinspires.ftc.teamcode.ivySample.Systems.Shooter;

@TeleOp (name = "Ivy Sample TeleOp")
public class IvySampleTeleOp extends OpMode {
    private Shooter shooter;
    private Intake intake;

    @Override
    public void init(){
        Scheduler.reset(); //clear last OpMode's commands

        //this is a bulk cache mode setting to optimize run speed, this is not necessary
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        //object constructor
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
    }

    @Override
    public void start(){
        //reset blocker servo position
        shooter.closeBlocker().schedule();
        //since FTC doesn't allow you to move things in INIT, we do it in start()
    }

    @Override
    public void loop(){
        //buttons control (I don't like this part of Ivy, doesn't have button binding)
        //shooter button commands
        if (gamepad1.leftTriggerWasPressed()){
            shooter.spinUp(Shooter.DEFAULT_RPM)
                    .then(instant(() -> gamepad1.rumble(300)))
                    .schedule();
        }
        if (gamepad1.leftTriggerWasReleased()) shooter.spinDown().schedule();

        //intake (collect) button commands
        if (gamepad1.rightTriggerWasPressed()) intake.collect().schedule();
        if (gamepad1.rightTriggerWasReleased()) intake.stop().schedule();

        //outtake button commands
        if (gamepad1.leftBumperWasPressed()) intake.outtake().schedule();
        if (gamepad1.leftBumperWasReleased()) intake.stop().schedule();

        //blocker button commands
        if (gamepad1.rightBumperWasPressed()) shooter.openBlocker().with(intake.feed()).schedule();
        if (gamepad1.rightBumperWasReleased()) shooter.closeBlocker().with(intake.stop()).schedule();

        //preset routine buttons commands
        if (gamepad1.yWasPressed()) Routines.shoot(shooter, intake, Shooter.DEFAULT_RPM, 1500).schedule();
        if (gamepad1.bWasPressed()) Routines.stopAll(shooter, intake).schedule();

        /** Important! You need this Scheduler.execute(), it is what actually "runs" your teleOp */
        Scheduler.execute();

        //telemetries
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getRpm(), shooter.getTargetRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.update();
    }

    @Override
    public void stop(){
        //remove all the remaining commands
        Scheduler.reset();
    }
}
