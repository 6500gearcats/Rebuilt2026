package frc.robot.subsystems.turret;

public final class HoodConstants {
  private HoodConstants() {}

  public static final double kHoodEncoderZeroRotations = 0.8496;
  public static final double kHoodMinPositionRotations = 0.012;
  public static final double kHoodMaxPositionRotations = 0.673;
  public static final double kHoodEncoderDiscontinuityPointRotations = 0.83;
  public static final int kTurretHoodID = 16;
  public static final int kTurretHoodEncoderID = 17;
  public static final double HOOD_INCREMENT = 0.034;
  public static final double SENSOR_RATIO = 1.0;
  public static final double STATIC_GAIN = 2.0;
  public static final double VELOCITY_GAIN = 0.02;
  public static final double POSITION_GAIN = 10.0;
}
