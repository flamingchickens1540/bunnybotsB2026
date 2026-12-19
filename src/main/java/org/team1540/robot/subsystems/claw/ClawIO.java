package org.team1540.robot.subsystems.claw;

import org.littletonrobotics.junction.AutoLog;

public interface ClawIO {

    @AutoLog
    class ClawIOInputs {
        public boolean connected = false;
        public double tempCelcius = 0;
        public double appliedVolts = 0;
        public double statorCurrentAmps = 0;
        public double supplyCurrentAmps = 0;
    }

    default void setVoltageLimited(double v) {}

    default void setVoltageDirect(double v) {}

    default void updateInputs(ClawIOInputs inputs) {}
}
