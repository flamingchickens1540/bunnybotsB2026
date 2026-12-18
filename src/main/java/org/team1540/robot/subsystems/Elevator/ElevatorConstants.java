package org.team1540.robot.subsystems.Elevator;

public class ElevatorConstants {
    public static final int LEADER_CAN_ID = 16;
    public static final int FOLLOWER_CAN_ID = 21;

    public static final int UPPER_LIMIT_ID = 2;
    public static final int LOWER_LIMIT_ID = 3;

    public static final int SUPPLY_LIMIT_AMPS = 60;
    public static final int STATOR_LIMIT_AMPS = 80;

    public static final double KP = 0;
    public static final double KI = 0;
    public static final double KD = 0.2;
    public static final double KS = 0;
    public static final double KV = 0;
    public static final double KG = 0;

    public static final double CRUISE_VELOCITY_MPS = 1400;
    public static final double MAX_ACCELERATION_MPS2 = 50;

    public static final double SETPOINT_TOLERANCE_M = 0.01;
    public static final double MAX_HEIGHT_M = 0;
}
