package org.team1540.robot.subsystems.Elevator;

import static org.team1540.robot.subsystems.Elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

public class Elevator extends SubsystemBase {
    public enum ElevatorStates {
        STOW(new LoggedTunableNumber("Elevator/Setpoints/Stow", 0)),
        HALF(new LoggedTunableNumber("Elevator/Setpoints/Half", 1)),
        FULL(new LoggedTunableNumber("Elevator/Setpoint/Full", 2));

        final DoubleSupplier height;

        ElevatorStates(DoubleSupplier height) {
            this.height = height;
        }
    }

    private final LoggedTunableNumber kP = new LoggedTunableNumber("Elevator/kP", KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Elevator/kI", KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Elevator/kD", KD);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Elevator/kS", KS);
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Elevator/kV", KV);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Elevator/kG", KG);

    ElevatorIO io;
    ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    Alert leaderDisconnectedAlert = new Alert("Elevator leader disconnected", Alert.AlertType.kError);
    Alert followerDisconnectedAlert = new Alert("Elevator follower disconnected", Alert.AlertType.kError);
    TrapezoidProfile profile = new TrapezoidProfile(new TrapezoidProfile.Constraints(CRUISE_VELOCITY_MPS, MAX_ACCELERATION_MPS2));
    double setpoint;

    boolean atBottom = false;
    Debouncer atBottomDebounce = new Debouncer(0.25);

    private Elevator(ElevatorIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // Processing data
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        atBottom = atBottomDebounce.calculate(
                inputs.elevatorStatorCurrentAmps[0] >= 80 && Math.abs(inputs.elevatorMotorVelocityRPS[0]) <= 0.05);

        // Updates PID/FF of motor if changed during tuning
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setElevatorFF(kS.get(), kV.get(), kG.get()), kS, kV, kG);
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setElevatorPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);

        leaderDisconnectedAlert.set(!inputs.elevatorConnected[0]);
        followerDisconnectedAlert.set(!inputs.elevatorConnected[1]);

        // Logging data
        LoggedTracer.record("Elevator");
    }

    public void setPosition(double positionMeters) {
        positionMeters = MathUtil.clamp(positionMeters, 0, MAX_HEIGHT_M);
        setpoint = positionMeters;
        io.setElevatorSetpoint(positionMeters);
    }

    @AutoLogOutput(key = "Elevator/AtSetpoint")
    public boolean isAtSetpoint() {
        return MathUtil.isNear(getSetpoint(), getPosition(), SETPOINT_TOLERANCE_M);
    }

    public void setVoltage(double voltage) {
        io.setElevatorVoltage(voltage);
    }

    public void stop() {
        io.setElevatorVoltage(0.0);
    }

    @AutoLogOutput(key = "Elevator/Setpoint")
    public double getSetpoint() {
        return setpoint;
    }

    public double timeToSetpoint(double setpoint) {
        profile.calculate(
                0,
                new TrapezoidProfile.State(getPosition(), getVelocity()),
                new TrapezoidProfile.State(setpoint, getVelocity())
        );
        return profile.totalTime();
    }

    @AutoLogOutput(key = "Elevator/TimeToSetpoint")
    public double timeToSetpoint() {
        return (isAtSetpoint() ? 0 : timeToSetpoint(getSetpoint()));
    }

    public double getPosition() {
        return inputs.positionMeters;
    }

    public double getVelocity() {
        return inputs.elevatorMotorVelocityRPS[0];
    }

    public void setBrakeMode(boolean isBrake) {
        io.setBrakeMode(isBrake);
    }

    public boolean isAtUpperLimit() {
        return inputs.atUpperLimit;
    }

    public boolean isAtLowerLimit() {
        return inputs.atLowerLimit;
    }

    // creating different types of elevatorz
    public Elevator createReal() {
        return new Elevator(new ElevatorIOTalonFX());
    }

    public Elevator createDummy() {
        return new Elevator(new ElevatorIO() {});
    }

    public void holdPosition() {
        setPosition(inputs.positionMeters);
    }

    public void resetPosition(double positionMeters) {
        io.resetPosition(positionMeters);
    }

    public Command commandToSetpoint(ElevatorStates state) {
        return (Commands.run(() -> setPosition(state.height.getAsDouble()), this)
                .until(this::isAtSetpoint));
        //                .handleInterrupt(this::holdPosition);
    }

    public Command manualCommand(DoubleSupplier input) {
        return Commands.runEnd(() -> setVoltage(input.getAsDouble() * 12.0), this::holdPosition, this);
    }

    public Command runSetpointCommand(ElevatorStates state) {
        return Commands.run(() -> setPosition(state.height.getAsDouble()), this);
    }

    public Command zeroCommand() {
        return Commands.deadline(
                        Commands.waitUntil(() -> atBottom).andThen(Commands.waitSeconds(0.25)),
                        commandToSetpoint(ElevatorStates.STOW)
                                .onlyIf(() -> getPosition() > ElevatorStates.STOW.height.getAsDouble())
                                .withTimeout(0.5)
                                .andThen(Commands.runOnce(() -> setVoltage(-2.5), this)))
                .andThen(Commands.runOnce(() -> resetPosition(0)), commandToSetpoint(ElevatorStates.STOW));
    }

}
