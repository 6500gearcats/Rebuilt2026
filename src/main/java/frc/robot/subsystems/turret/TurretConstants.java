package frc.robot.subsystems.turret;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class TurretConstants {
  private TurretConstants() {}

  public static final double kTurretMinAngleDegrees = -110.0;
  public static final double kTurretMaxAngleDegrees = 110.0;
  // Preserve the previous manual-control margin inside the end positions.
  public static final double kTurretManualMinAngleDegrees = -102.0;
  public static final double kTurretManualMaxAngleDegrees = 102.0;
  public static final Transform2d ROBOT_TO_TURRET_BASE = new Transform2d(
      new Translation2d(-0.1524, 0.0635),
      new Rotation2d(Math.PI));
  public static final int kTurretYawMotorID = 12;
  public static final int kTurretEncoderID = 15;
  public static final double slot0_kS = 0.2;
  public static final double slot0_kV = 5;
  public static final double slot0_kA = 3;
  public static final double slot0_kP = 3;
  public static final double slot0_kI = 0;
  public static final double slot0_kD = 0.4;
  public static final double slot1_kS = 0.2;
  public static final double slot1_kI = 0;
  public static final double slot2_kS = 0.20757;
  public static final double slot2_kV = 0.1;
  public static final double slot2_kA = 0.001;
  public static final double slot2_kP = 100;
  public static final double slot2_kI = 0;
  public static final double slot2_kD = 0.365;
}
