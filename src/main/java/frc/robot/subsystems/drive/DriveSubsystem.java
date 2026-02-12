package frc.robot.subsystems.drive;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator3d;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.Odometry3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import frc.robot.vision.Camera;

// a dummy drivetrain system
public class DriveSubsystem extends SubsystemBase {

    private final SwerveDrivePoseEstimator poseEstimator2d = new SwerveDrivePoseEstimator(
        new SwerveDriveKinematics(
            new Translation2d(1,1),
            new Translation2d(1,-1),
            new Translation2d(-1,1),
            new Translation2d(-1,-1)
        ),
        new Rotation2d(),
        new SwerveModulePosition[]{
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition(),
            new SwerveModulePosition()
        },
        new Pose2d());
    private final List<Camera> cameras;
    public DriveSubsystem(Camera... cameras) {
        this.cameras = Arrays.asList(cameras);
    }

    @Override
    public void periodic() {
        for (Camera camera : cameras) {
            var res = camera.getSQPNPEstimate();
            if (res.isPresent()) {
                poseEstimator2d.addVisionMeasurement(
                    res.get().pose(),
                    res.get().timestampSeconds(),
                    res.get().stdDevs()
                );
            }
        }
        System.out.println(poseEstimator2d.getEstimatedPosition());
    }

}
