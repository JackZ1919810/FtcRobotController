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
 * Step 2: TODOs A to E (intake only). Step 3: TODOs F to K (shooter and shoot three).
 */
@TeleOp(name = "Ivy Workshop", group = "Workshop")
public class IvyWorkshopTeleOp extends OpMode {
    private Intake intake;
    // TODO F (Step 3): add a Shooter field

    @Override
    public void init() {
        // TODO A: clear anything left in the scheduler by the last OpMode
        intake = new Intake(hardwareMap);
        // TODO G (Step 3): create the shooter
    }

    // TODO H (Step 3): add start() and schedule shooter.closeBlocker() there. Nothing may move during INIT.

    @Override
    public void loop() {
        // TODO B: right trigger pressed  -> schedule intake.collect()
        // TODO C: right trigger released -> schedule intake.stop()
        // TODO D: left trigger pressed   -> schedule intake.unjam()
        // TODO I (Step 3): A pressed -> spin up to Shooter.DEFAULT_RPM
        //                  B pressed -> spin down
        //                  Y pressed -> shootThree()

        // TODO E: run one step of every scheduled command

        telemetry.update();
    }

    // TODO J (Step 3): add stop() and clear the scheduler there too

    // TODO K (Step 3): private Command shootThree() -> spin up to Shooter.DEFAULT_RPM, then run feedOne()
    //                  three times while the intake runs at Intake.FEED_POWER, then spin down.
    //                  Hint: sequential, deadline, repeat.
}
