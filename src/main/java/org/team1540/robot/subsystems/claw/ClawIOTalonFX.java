package org.team1540.robot.subsystems.claw;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class ClawIOTalonFX implements ClawIO{
    private final TalonFX motor = new TalonFX(ClawConstants.MOTOR_ID);

    private final StatusSignal<Temperature> tempCelcius = motor.getDeviceTemp();
    private final StatusSignal<Voltage> voltage = motor.getMotorVoltage();
    private final StatusSignal<Current> statorCurrentAmps = motor.getStatorCurrent();
    private final StatusSignal<Current> supplyCurrentAmps = motor.getSupplyCurrent();

    @Override
    public void updateInputs(ClawIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(voltage, statorCurrentAmps,supplyCurrentAmps, tempCelcius).isOK();
        inputs.tempCelcius = tempCelcius.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
        inputs.appliedVolts = voltage.getValueAsDouble();
    }

    @Override
    public void setVoltageDirect(double v) {
        motor.setVoltage(v);
    }

    @Override
    public void setVoltageLimited(double v) {
        v = v/(ClawConstants.LARGE_LIMIT-ClawConstants.MIN_LIMIT);
        motor.setVoltage(v);

    }
}
