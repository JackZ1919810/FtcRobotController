package org.firstinspires.ftc.teamcode.ivySample.ivyDrive;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

/** Timed moves: forward, strafe right, turn. Distances change with the battery. */
@Autonomous(name = "Ivy Drive Auto")
public class IvyDriveAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        Scheduler.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        MecanumDrive drive = new MecanumDrive(hardwareMap);

        Command auto = sequential(
                drive.driveFor(0.4, 0, 0, 1000),   // forward 1 s
                waitMs(300),                       // settle
                drive.driveFor(0, 0.4, 0, 800),    // strafe right 0.8 s
                drive.driveFor(0, 0, 0.3, 600)     // turn clockwise 0.6 s
        );

        waitForStart();
        auto.schedule();

        while (opModeIsActive()) {
            Scheduler.execute();
            telemetry.addData("Auto running", auto.isScheduled());
            telemetry.update();
        }
    }
}
