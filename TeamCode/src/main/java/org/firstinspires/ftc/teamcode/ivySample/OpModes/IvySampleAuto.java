package org.firstinspires.ftc.teamcode.ivySample.OpModes;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import org.firstinspires.ftc.teamcode.ivySample.Systems.Intake;
import org.firstinspires.ftc.teamcode.ivySample.Commands.Routines;
import org.firstinspires.ftc.teamcode.ivySample.Systems.Shooter;

@Autonomous(name = "Ivy Sample Auto")
public class IvySampleAuto extends LinearOpMode{

    @Override
    public void runOpMode(){
        Scheduler.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);

        Command auto = sequential(
                shooter.closeBlocker(),
                Routines.shoot(shooter, intake, Shooter.DEFAULT_RPM, 1500),
                intake.collect().raceWith(waitMs(2000)),
                Routines.shoot(shooter, intake, Shooter.DEFAULT_RPM, 1500)
        );

        waitForStart();
        auto.schedule();

        while (opModeIsActive()){
            Scheduler.execute();
        }
    }
}
