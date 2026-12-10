package org.firstinspires.ftc.teamcode.ivySample.ivyDrive;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * gamepad1:
 *   Left stick            drive + strafe     Right stick X       turn
 *   Right bumper (hold)   slow mode          D-pad left/right    nudge sideways
 */
@TeleOp(name = "Ivy Drive TeleOp")
public class IvyDriveTeleOp extends OpMode {
    private static final double SLOW = 0.4;
    private static final double NUDGE_POWER = 0.3, NUDGE_MS = 200;

    private MecanumDrive drive;

    @Override
    public void init() {
        Scheduler.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new MecanumDrive(hardwareMap);
    }

    /** 1.0, or SLOW while the right bumper is held. */
    private double speed() {
        return gamepad1.right_bumper ? SLOW : 1.0;
    }

    @Override
    public void start() {
        // Scheduled once. The lambdas read the sticks every loop.
        drive.teleopDrive(
                () -> -gamepad1.left_stick_y * speed(),   // stick up is negative
                () -> gamepad1.left_stick_x * speed(),
                () -> gamepad1.right_stick_x * speed()
        ).schedule();
    }

    @Override
    public void loop() {
        // A nudge takes the drive for 200 ms. teleopDrive pauses, then resumes on its own.
        if (gamepad1.dpadLeftWasPressed())  drive.driveFor(0, -NUDGE_POWER, 0, NUDGE_MS).schedule();
        if (gamepad1.dpadRightWasPressed()) drive.driveFor(0, NUDGE_POWER, 0, NUDGE_MS).schedule();

        Scheduler.execute();

        telemetry.addData("Slow mode", gamepad1.right_bumper);
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
    }
}
