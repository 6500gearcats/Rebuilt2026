package frc.robot.subsystems;

public final class DriveConstants {
  private DriveConstants() {}

  public static final double SNURBO_SCALE = 0.15;
  public static final double DRIVER_DEADBAND = 0.1;
  public static final double MAX_ANGULAR_RATE = 0.75 * 2 * Math.PI; // radians per second
  public static final double TRANSLATION_P = 10;
  public static final double ROTATION_P = 7;
}
