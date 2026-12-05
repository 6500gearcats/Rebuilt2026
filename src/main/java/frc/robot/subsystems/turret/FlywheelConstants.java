package frc.robot.subsystems.turret;

public final class FlywheelConstants {
  private FlywheelConstants() {}

  public static final int kShooterMotorTopID = 13;
  public static final int kShooterMotorBottomID = 14;
  public static final double slot0_kS = 0.28342;
  public static final double slot0_kV = 0.075434;
  public static final double slot0_kA = 0.0055825;
  public static final double slot0_kP = 0.3;
  public static final double slot0_kI = 0;
  public static final double slot0_kD = 0.00005;
  public static final double SPEED_TOLERANCE_RPS = 2.0;
  public static final double SPEED_STABLE_TIME_SECONDS = 0.08;
  public static final double SENSOR_RATIO = 0.6;
}
