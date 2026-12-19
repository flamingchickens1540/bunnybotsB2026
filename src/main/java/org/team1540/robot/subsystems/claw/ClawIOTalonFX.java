package org.team1540.robot.subsystems.claw;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class ClawIOTalonFX implements ClawIO {
    private final TalonFX motor = new TalonFX(ClawConstants.MOTOR_ID);
    private final VoltageOut voltageRequest = new VoltageOut(0);

    private final StatusSignal<Temperature> tempCelcius = motor.getDeviceTemp();
    private final StatusSignal<Voltage> voltage = motor.getMotorVoltage();
    private final StatusSignal<Current> statorCurrentAmps = motor.getStatorCurrent();
    private final StatusSignal<Current> supplyCurrentAmps = motor.getSupplyCurrent();

    public ClawIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        // Hardware current limits handle stalls smoothly at 1kHz without pulsing
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = ClawConstants.LARGE_LIMIT; // e.g., 30-40A
        config.CurrentLimits.StatorCurrentLimitEnable = true;

        // Brake mode helps hold the game piece without needing high constant power
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        // Smooth voltage ramping (takes 0.1s to reach full voltage, preventing harsh jerks)
        config.OpenLoopRamps.VoltageOpenLoopRampPeriod = 0.1;

        motor.getConfigurator().apply(config);

        // Ensure AdvantageKit logs update smoothly at 50Hz
        BaseStatusSignal.setUpdateFrequencyForAll(50.0, voltage, statorCurrentAmps, supplyCurrentAmps, tempCelcius);
        motor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(ClawIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(voltage, statorCurrentAmps, supplyCurrentAmps, tempCelcius)
                .isOK();
        inputs.tempCelcius = tempCelcius.getValueAsDouble();
        inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
        inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
        inputs.appliedVolts = voltage.getValueAsDouble();
    }

    @Override
    public void setVoltageDirect(double v) {
        motor.setControl(voltageRequest.withOutput(v));
    }

    @Override
    public void setVoltageLimited(double v) {
        // Let the TalonFX hardware stator limit smoothly cap the torque instead of cutting to 0V
        motor.setControl(voltageRequest.withOutput(v));
    }
}
