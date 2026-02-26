package frc.robot.subsystems;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;

public class QuestNavSubsystem extends SubsystemBase {

  private final QuestNav questNav = new QuestNav();
  private final DriveSubsystem driveSubsystem;

  // How much to trust QuestNav measurements (lower = more trust)
  private static final Matrix<N3, N1> QUESTNAV_STD_DEVS = VecBuilder.fill(
      0.02,  // 2cm in X
      0.02,  // 2cm in Y
      0.035  // ~2 degrees rotation
  );

  // Offset from robot center to QuestNav device.
  // Adjust X/Y/Z (meters) and rotation (radians) to match your physical mounting.
  private static final Transform3d ROBOT_TO_QUEST = new Transform3d(
      0.0, 0.0, 0.0,
      new Rotation3d(0.0, 0.0, 0.0));

  public QuestNavSubsystem(DriveSubsystem driveSubsystem) {
    this.driveSubsystem = driveSubsystem;
  }

  @Override
  public void periodic() {
    questNav.commandPeriodic();

    for (PoseFrame questFrame : questNav.getAllUnreadPoseFrames()) {
      if (questFrame.isTracking()) {
        Pose3d questPose = questFrame.questPose3d();
        double timestamp = questFrame.dataTimestamp();

        // Transform from QuestNav pose to robot center pose
        Pose3d robotPose = questPose.transformBy(ROBOT_TO_QUEST.inverse());

        driveSubsystem.addVisionMeasurement(robotPose.toPose2d(), timestamp, QUESTNAV_STD_DEVS);
      }
    }
  }
}