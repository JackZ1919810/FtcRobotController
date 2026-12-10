package org.firstinspires.ftc.teamcode.ivySample.OpModes;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.*;

import org.firstinspires.ftc.teamcode.ivySample.Systems.Intake;
import org.firstinspires.ftc.teamcode.ivySample.Commands.Routines;
import org.firstinspires.ftc.teamcode.ivySample.Systems.Shooter;

/** Same controls as IvySampleTeleOp, bound with lambdas. */
@TeleOp(name = "Ivy Lambda TeleOp")
public class IvyLambdaTeleOp extends OpMode {
    private final List<Runnable> bindings = new ArrayList<>();
    private Shooter shooter;
    private Intake intake;

    /** Each loop: if edge is true, schedule a NEW command from the factory. */
    private void bind(BooleanSupplier edge, Supplier<Command> command) {
        bindings.add(() -> {
            if (edge.getAsBoolean()) command.get().schedule();
        });
    }

    @Override
    public void init() {
        Scheduler.reset();
        bindings.clear();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);

        bind(() -> gamepad1.leftTriggerWasPressed(),
                () -> shooter.spinUp(Shooter.DEFAULT_RPM).then(instant(() -> gamepad1.rumble(300))));
        bind(() -> gamepad1.leftTriggerWasReleased(), shooter::spinDown);
        bind(() -> gamepad1.rightTriggerWasPressed(), intake::collect);
        bind(() -> gamepad1.rightTriggerWasReleased(), intake::stop);
        bind(() -> gamepad1.leftBumperWasPressed(), intake::outtake);
        bind(() -> gamepad1.leftBumperWasReleased(), intake::stop);
        bind(() -> gamepad1.rightBumperWasPressed(), () -> shooter.openBlocker().with(intake.feed()));
        bind(() -> gamepad1.rightBumperWasReleased(), () -> shooter.closeBlocker().with(intake.stop()));
        bind(() -> gamepad1.yWasPressed(), () -> Routines.shoot(shooter, intake, Shooter.DEFAULT_RPM, 1500));
        bind(() -> gamepad1.bWasPressed(), () -> Routines.stopAll(shooter, intake));
    }

    @Override
    public void start() {
        shooter.closeBlocker().schedule();   // nothing moves during INIT
    }

    @Override
    public void loop() {
        bindings.forEach(Runnable::run);   // reads each edge once
        Scheduler.execute();

        telemetry.addData("RPM", "%.0f / %.0f", shooter.getRpm(), shooter.getTargetRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
    }
}
