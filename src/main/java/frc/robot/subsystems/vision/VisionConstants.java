package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import org.photonvision.simulation.SimCameraProperties;

public final class VisionConstants {
  private VisionConstants() {}

  // The layout of the AprilTags on the field
  public static final AprilTagFieldLayout kTagLayout = AprilTagFields.kDefaultField.loadAprilTagLayoutField();

  // The standard deviations of our vision estimated poses, which affect
  // correction rate
  // ! (Fake values. Experiment and determine estimation noise on an actual
  // robot.)
  public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(.5, .5, Units.degreesToRadians(20));
  public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(.5, .5, Units.degreesToRadians(5));

  public static final String LEFT_CAM_NAME = "left";
  public static final Translation3d LEFT_CAM_POSITION = new Translation3d(-0.2984, 0.3175, 0.3175);
  public static final Rotation3d LEFT_CAM_ROTATION = new Rotation3d(0.0, -Math.PI / 12, Math.PI / 2);
  public static final String BACK_LEFT_NAME = "back_left";
  public static final Translation3d BACK_LEFT_POSITION = new Translation3d(-0.31115, 0.266, 0.3937);
  public static final Rotation3d BACK_LEFT_ROTATION = new Rotation3d(0.0, -Math.PI / 12, Math.PI);
  public static final String BACK_RIGHT_NAME = "back_right";
  public static final Translation3d BACK_RIGHT_POSITION = new Translation3d(-0.31115, -0.1524, 0.3937);
  public static final Rotation3d BACK_RIGHT_ROTATION = new Rotation3d(0.0, -Math.PI / 12, Math.PI);
  public static final String RIGHT_CAM_NAME = "right";
  public static final Translation3d RIGHT_CAM_POSITION = new Translation3d(-0.2984, -0.19685, 0.3175);
  public static final Rotation3d RIGHT_CAM_ROTATION = new Rotation3d(0.0, -Math.PI / 12, -Math.PI / 2);
  public static final Translation3d SIM_POSITION = new Translation3d(0.1, 0, 0.5);
  public static final Rotation3d SIM_ROTATION = new Rotation3d(0, Math.toRadians(-15), 0);

  public static SimCameraProperties simulationProperties() {
    var properties = new SimCameraProperties();
    properties.setCalibration(640, 480, Rotation2d.fromDegrees(100));
    properties.setCalibError(0.25, 0.08);
    properties.setFPS(60);
    properties.setAvgLatencyMs(35);
    properties.setLatencyStdDevMs(5);
    return properties;
  }
}
