package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import java.util.concurrent.atomic.AtomicInteger;
import edu.wpi.first.wpilibj2.command.Commands;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.wpilibj.Timer;
import java.util.Optional;
import frc.robot.subsystems.vision.PoseEstimate;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionEstimate;
import frc.robot.subsystems.vision.VisionIO;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class BaselineTest {
  private static SwerveDriveKinematics testKinematics() {
    return new SwerveDriveKinematics(new Translation2d(.3, .3), new Translation2d(.3, -.3),
        new Translation2d(-.3, .3), new Translation2d(-.3, -.3));
  }

  @Test
  void snurboScalesTranslationAndTurnOnlyWhileHeld() {
    var drive = new SwerveRequest.FieldCentric();
    var idle = new SwerveRequest.Idle();
    for (boolean held : new boolean[] {false, true, false}) {
      RobotContainer.driverRequest(true, held, -1, 1, -1, 4, drive, idle);
      double scale = held ? 0.15 : 1;
      assertEquals(4 * scale, drive.VelocityX, 1e-9);
      assertEquals(-4 * scale, drive.VelocityY, 1e-9);
      assertEquals(1.5 * Math.PI * scale, drive.RotationalRate, 1e-9);
    }
    assertSame(idle, RobotContainer.driverRequest(false, true, -1, 1, -1, 4, drive, idle));
  }

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  @Test
  void heldStickOnlyDrivesInEnabledTeleop() {
    var idle = new SwerveRequest.Idle();
    var drive = new SwerveRequest.FieldCentric();
    try {
      DriverStationSim.setDsAttached(true);
      for (int mode = 0; mode < 3; mode++) {
        DriverStationSim.setEnabled(mode != 0);
        DriverStationSim.setAutonomous(mode == 1);
        DriverStationSim.notifyNewData();
        var output = RobotContainer.driverRequest(DriverStation.isTeleopEnabled(), false,
            -1, 1, 0.05, 4, drive, idle);
        assertSame(mode == 2 ? drive : idle, output);
      }
      assertEquals(4, drive.VelocityX);
      assertEquals(-4, drive.VelocityY);
      assertEquals(0, drive.RotationalRate);
    } finally {
      DriverStationSim.resetData();
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void startButtonResetsHeadingInTeleop() {
    var scheduler = CommandScheduler.getInstance();
    var controller = new CommandXboxController(0);
    var simulatedController = new XboxControllerSim(controller.getHID());
    var resets = new AtomicInteger();
    RobotContainer.bindHeadingReset(controller,
        Commands.runOnce(resets::incrementAndGet));
    try {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEnabled(true);
      DriverStationSim.setAutonomous(true);
      simulatedController.setStartButton(true);
      DriverStationSim.notifyNewData();
      scheduler.run();
      assertEquals(0, resets.get());
      simulatedController.setStartButton(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.notifyNewData();
      scheduler.run();
      simulatedController.setStartButton(true);
      DriverStationSim.notifyNewData();
      scheduler.run();
      assertEquals(1, resets.get());
    } finally {
      scheduler.getDefaultButtonLoop().clear();
      DriverStationSim.resetData();
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void wheelOdometryContinuesFromResetPoseWithoutCameraFrames() {
    var wheels = new SwerveModulePosition[4];
    for (int i = 0; i < wheels.length; i++) {
      wheels[i] = new SwerveModulePosition();
    }
    var vision = new Vision(testKinematics(), () -> Rotation2d.kZero, () -> wheels, Pose2d::new);
    try {
      var start = new Pose2d(3, 4, Rotation2d.kCCW_90deg);
      vision.resetVisionPose(start);
      assertEquals(start, vision.getEstimatedPose());
      for (var wheel : wheels) {
        wheel.distanceMeters = 1;
      }
      vision.periodic();
      assertEquals(3, vision.getEstimatedPose().getX(), 1e-6);
      assertEquals(5, vision.getEstimatedPose().getY(), 1e-6);
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(vision);
    }
  }

  @Test
  void timestampedCameraObservationCorrectsPoseAndOdometryContinues() {
    var camera = new TestCamera();
    var wheels = new SwerveModulePosition[4];
    java.util.Arrays.setAll(wheels, i -> new SwerveModulePosition());
    var vision = new Vision(testKinematics(), () -> Rotation2d.kZero, () -> wheels, Pose2d::new, camera);
    try {
      vision.periodic();
      var observation = new PoseEstimate();
      observation.pose = new Pose2d(2, 0, Rotation2d.kZero);
      observation.timestampSeconds = Timer.getFPGATimestamp();
      camera.nextEstimate = Optional.of(new VisionEstimate(observation));
      vision.periodic();
      double correctedX = vision.getEstimatedPose().getX();
      assertTrue(correctedX > 0 && correctedX < 2);
      for (var wheel : wheels) {
        wheel.distanceMeters = 1;
      }
      vision.periodic();
      assertEquals(correctedX + 1, vision.getEstimatedPose().getX(), 1e-6);
      assertEquals(vision.getEstimatedPose(), vision.m_field.getRobotPose());
      assertEquals(Pose2d.kZero, vision.m_field.getObject("Simulated drivetrain").getPose());
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(vision);
    }
  }

  private static final class TestCamera implements VisionIO {
    Optional<VisionEstimate> nextEstimate = Optional.empty();

    public Optional<VisionEstimate> getVisionEst() {
      var result = nextEstimate;
      nextEstimate = Optional.empty();
      return result;
    }

    public String getName() { return "test"; }
    public boolean isConnected() { return true; }
    public boolean forPoseEstimation() { return true; }
    public boolean hasTargets() { return false; }
    public boolean hasChossenTarget(int id) { return false; }
    public double getBestYaw() { return 0; }
    public double getBestPitch() { return 0; }
    public double getBestRange() { return 0; }
    public double getChosenTargetYaw(int id) { return 0; }
    public double getChosenTargetPitch(int id) { return 0; }
    public double getChosenTargetSkew(int id) { return 0; }
    public double getChosenTargetRange(int id) { return 0; }
  }
}
