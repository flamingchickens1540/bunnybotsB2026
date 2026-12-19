package org.team1540.robot.subsystems.claw;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;

public class Claw extends SubsystemBase {
    final ClawIO io;
    private ClawIOInputsAutoLogged inputs = new ClawIOInputsAutoLogged();

    private Claw(ClawIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        LoggedTracer.record("claw");
        Logger.processInputs("claw", inputs);
    }

    public Command in() {
        return this.run(() -> {
                    io.setVoltageLimited(6);
                })
                .finallyDo(() -> {
                    io.setVoltageDirect(0);
                });
    }

    public Command out() {
        return this.run(() -> {
                    io.setVoltageDirect(-6);
                })
                .withTimeout(0.1)
                .finallyDo(() -> {
                    io.setVoltageDirect(0);
                });
    }

    public static Claw createReal() {
        return new Claw(new ClawIOTalonFX());
    }
}
