// Ordinate 2D, FRC plugin step 4: the Limelight's AprilTag pose fused into the robot's own position (reports/12-frc-plugin.md 0A step 4).
// Uses the team's LimelightHelpers.java and the Tuner X drivetrain's addVisionMeasurement, which takes the FPGA time.
package frc.robot.studio;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;

import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Keeps the robot's position right with the Limelight, so the studio's field and the real floor agree (the tags define the frame).
 * Call {@link #update} every loop (robotPeriodic) and {@link #seed} while disabled, before a run.
 */
public final class LimelightFusion {
    private LimelightFusion() {}

    /**
     * MegaTag2 (needs the robot's heading, given here): adds the camera's pose to the drivetrain's estimate when at least one tag is seen
     * and the robot is not spinning fast. Returns true when a measurement was used.
     */
    public static boolean update(CommandSwerveDrivetrain drivetrain, String limelight) {
        var state = drivetrain.getState();
        LimelightHelpers.SetRobotOrientation(limelight, state.Pose.getRotation().getDegrees(), 0, 0, 0, 0, 0);
        LimelightHelpers.PoseEstimate est = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelight);
        if (est == null || est.tagCount == 0) return false;
        if (Math.abs(state.Speeds.omegaRadiansPerSecond) > Math.toRadians(360)) return false;   // a spinning robot's tags blur
        // trust x and y to about 0.7 m at first (the drivetrain blends it with the wheels); never the heading (MegaTag2 takes it from the gyro)
        drivetrain.addVisionMeasurement(est.pose, est.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
        return true;
    }

    /**
     * MegaTag1 (no heading needed): while the robot is disabled and stands still, puts the robot exactly where two or more tags say,
     * heading included, so MegaTag2 starts from the right heading. Returns true when it did.
     */
    public static boolean seed(CommandSwerveDrivetrain drivetrain, String limelight) {
        LimelightHelpers.PoseEstimate est = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelight);
        if (est == null || est.tagCount < 2 || est.avgTagDist > 4.0) return false;
        Pose2d p = est.pose;
        drivetrain.resetPose(p);
        return true;
    }
}
