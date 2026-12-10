package org.firstinspires.ftc.teamcode.workshop;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import static com.pedropathing.ivy.groups.Groups.*;

/*
 * Workshop controls (gamepad1):
 *   Right trigger (hold)  intake (left motor)   Left trigger (tap)  unjam
 *   A                     spin up               B                   spin down
 *   Y                     shoot three
 *
 * Solution for Steps 2 and 3. Letters match the TODOs on the ivy-workshop branch.
 */
@TeleOp(name = "Ivy Workshop", group = "Workshop")
public class IvyWorkshopTeleOp extends OpMode {
    private Intake intake;
    private Shooter shooter;                        // F

    @Override
    public void init() {
        Scheduler.reset();   // A: the scheduler is static: clear the last OpMode's commands
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);         // G
    }

    @Override
    public void start() {
        shooter.closeBlocker().schedule();          // H: nothing moves during INIT
    }

    @Override
    public void loop() {
        // 1. Buttons -> schedule commands (one schedule per press)
        if (gamepad1.rightTriggerWasPressed())  intake.collect().schedule();    // B
        if (gamepad1.rightTriggerWasReleased()) intake.stop().schedule();       // C
        if (gamepad1.leftTriggerWasPressed())   intake.unjam().schedule();      // D
        if (gamepad1.aWasPressed()) shooter.spinUp(Shooter.DEFAULT_RPM).schedule();   // I
        if (gamepad1.bWasPressed()) shooter.spinDown().schedule();
        if (gamepad1.yWasPressed()) shootThree().schedule();

        // 2. Run one step of every scheduled command
        Scheduler.execute();                        // E

        // 3. Telemetry
        telemetry.addData("Shooter RPM", "%.0f / %.0f", shooter.getRpm(), shooter.getTargetRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();                          // J
    }

    /** K: spin up, feed three balls while the intake pushes, spin down. */
    private Command shootThree() {
        return sequential(
                shooter.spinUp(Shooter.DEFAULT_RPM),
                deadline(
                        repeat(shooter.feedOne(), 3),
                        intake.run(Intake.FEED_POWER)
                ),
                shooter.spinDown()
        );
    }
}
