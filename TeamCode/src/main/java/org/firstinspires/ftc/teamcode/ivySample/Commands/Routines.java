package org.firstinspires.ftc.teamcode.ivySample.Commands;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.ivySample.Systems.Intake;
import org.firstinspires.ftc.teamcode.ivySample.Systems.Shooter;

/**these are the special commands that use multiple mechanisms.*/
public final class Routines {
    static final double SPIN_UP_TIMEOUT_MS = 1500; //timeout for the shooter ramp-up

    private Routines(){}

    //shooter sequence
    public static Command shoot(Shooter shooter, Intake intake, double rpm, double feedMs){
        return sequential(
                shooter.spinUp(rpm).raceWith(waitMs(SPIN_UP_TIMEOUT_MS)), //Ramp-up
                deadline(
                        waitMs(feedMs),
                        shooter.openBlocker(),
                        intake.feed()
                ), //Open blocker and feed for 'feedMs' milliseconds,
                shooter.spinDown() //stop the shooter
        );
    }

    public static Command stopAll(Shooter shooter, Intake intake){
        //Basically stop everything
        return parallel(
                shooter.spinDown(),
                shooter.closeBlocker(),
                intake.stop()
        );
    }

}
