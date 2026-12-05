package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static frc.robot.subsystems.DriveConstants.DRIVER_DEADBAND;
import static frc.robot.subsystems.DriveConstants.MAX_ANGULAR_RATE;
import static frc.robot.subsystems.DriveConstants.SNURBO_SCALE;
import static frc.robot.subsystems.vision.VisionConstants.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.photonvision.PhotonVisionIO;
import frc.robot.subsystems.vision.photonvision.PhotonVisionSimIO;

public class RobotContainer {
  private final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  private final CommandXboxController driver = new CommandXboxController(Constants.OIConstants.kDriverControllerPort);
  private final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
      .withDeadband(maxSpeed * DRIVER_DEADBAND)
      .withRotationalDeadband(MAX_ANGULAR_RATE * DRIVER_DEADBAND);
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  public RobotContainer() {
    Vision vision = new Vision(drivetrain.getKinematics(), drivetrain.rotationSupplier(), drivetrain.modulePositionsSupplier(),
        drivetrain.poseSupplier(), createCameras());
    drivetrain.configureAutoBuilder(vision::getEstimatedPose, vision::resetVisionPose);
    drivetrain.registerTelemetry(new Telemetry(maxSpeed)::telemeterize);
    drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> driverRequest(DriverStation.isTeleopEnabled(),
        driver.getHID().getRightBumperButton(), driver.getLeftY(), driver.getLeftX(), driver.getRightX(), maxSpeed, drive, idle)));
    RobotModeTriggers.disabled().whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true));
    bindHeadingReset(driver, drivetrain.runOnce(this::resetHeading));
  }

  static void bindHeadingReset(CommandXboxController controller, Command reset) {
    controller.start().and(DriverStation::isTeleopEnabled).onTrue(reset);
  }

  void resetHeading() {
    drivetrain.seedFieldCentric();
  }

  static SwerveRequest driverRequest(boolean teleop, boolean snurbo, double forward, double strafe, double turn,
      double maxSpeed, SwerveRequest.FieldCentric drive, SwerveRequest.Idle idle) {
    if (!teleop) {
      return idle;
    }
    double scale = snurbo ? SNURBO_SCALE : 1.0;
    return drive.withVelocityX(MathUtil.applyDeadband(-forward, DRIVER_DEADBAND) * maxSpeed * scale)
        .withVelocityY(MathUtil.applyDeadband(-strafe, DRIVER_DEADBAND) * maxSpeed * scale)
        .withRotationalRate(MathUtil.applyDeadband(-turn, DRIVER_DEADBAND) * MAX_ANGULAR_RATE * scale);
  }

  private static VisionIO[] createCameras() {
    if (RobotBase.isSimulation()) {
      return new VisionIO[] {new PhotonVisionSimIO("photonvision", true, simulationProperties(),
          SIM_POSITION, SIM_ROTATION)};
    }
    return new VisionIO[] {
        new PhotonVisionIO(RIGHT_CAM_NAME, true, RIGHT_CAM_POSITION, RIGHT_CAM_ROTATION),
        new PhotonVisionIO(BACK_RIGHT_NAME, true, BACK_RIGHT_POSITION, BACK_RIGHT_ROTATION),
        new PhotonVisionIO(BACK_LEFT_NAME, true, BACK_LEFT_POSITION, BACK_LEFT_ROTATION),
        new PhotonVisionIO(LEFT_CAM_NAME, true, LEFT_CAM_POSITION, LEFT_CAM_ROTATION)
    };
  }
}
