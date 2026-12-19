package org.team1540.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.team1540.robot.subsystems.Elevator.Elevator;

public class RobotContainer {
    CommandXboxController controller = new CommandXboxController(0);
    Elevator elevator = Elevator.createReal();

    /** The container for the robot. Contains subsystems, IO devices, and commands. */
    public RobotContainer() {
        configureButtonBindings();
        configureAutoRoutines();
    }

    private void configureButtonBindings() {
        elevator.setDefaultCommand(elevator.voltage(() -> controller.getLeftY()));

        controller.a().whileTrue(elevator.toPose(Elevator.ElevatorStates.HALF));
        controller.b().whileTrue(elevator.toPose(Elevator.ElevatorStates.STOW));
        controller.y().whileTrue(elevator.toPose(Elevator.ElevatorStates.FULL));
    }

    private void configureAutoRoutines() {}

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
