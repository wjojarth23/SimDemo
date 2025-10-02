package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.aprilTagLayout;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.LinkedList;
import java.util.List;
import java.util.function.Supplier;

/** IO implementation for simulation that approximates Limelight behavior without PhotonVision. */
public class VisionIOLimelightSim implements VisionIO {
    private final Supplier<Pose2d> poseSupplier;

    public VisionIOLimelightSim(Supplier<Pose2d> poseSupplier) {
        this.poseSupplier = poseSupplier;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = true;

        Pose2d robot = poseSupplier.get();

        // Find nearest tag
        AprilTag nearestTag = null;
        double nearestDist = Double.POSITIVE_INFINITY;
        for (var tag : aprilTagLayout.getTags()) {
            Pose3d tagPose = tag.pose;
            double dist = robot.getTranslation().getDistance(tagPose.toPose2d().getTranslation());
            if (dist < nearestDist) {
                nearestDist = dist;
                nearestTag = tag;
            }
        }

        if (nearestTag == null) {
            inputs.latestTargetObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
            inputs.poseObservations = new PoseObservation[0];
            inputs.tagIds = new int[0];
            return;
        }

        // Compute yaw (tx) and pitch (ty) approximations in degrees
        Pose3d nearestTagPose = nearestTag.pose;
        Translation2d toTag2d = nearestTagPose.toPose2d().getTranslation().minus(robot.getTranslation());
        Rotation2d bearing = new Rotation2d(toTag2d.getX(), toTag2d.getY());
        Rotation2d yawError = bearing.minus(robot.getRotation());

        // Simple pitch estimate using height difference and 2D distance
        double dz = nearestTagPose.getZ();
        double dxy = toTag2d.getNorm();
        double pitchRad = Math.atan2(dz, dxy);

        inputs.latestTargetObservation =
                new TargetObservation(Rotation2d.fromRadians(yawError.getRadians()), Rotation2d.fromRadians(pitchRad));

        // Provide a basic pose observation akin to MegaTag1 using true tag pose and bearing
        List<PoseObservation> obs = new LinkedList<>();
        // Synthesize a small ambiguity and average distance
        double avgDist = Math.hypot(dxy, dz);
        obs.add(new PoseObservation(
                edu.wpi.first.wpilibj.Timer.getFPGATimestamp(),
                // In sim we already know the ground truth robot pose approximately as 3d with z=0
                new Pose3d(
                        robot.getX(),
                        robot.getY(),
                        0.0,
                        new Rotation3d(0.0, 0.0, robot.getRotation().getRadians())),
                0.05,
                1,
                avgDist,
                PoseObservationType.MEGATAG_1));

        inputs.poseObservations = obs.toArray(new PoseObservation[0]);
        inputs.tagIds = new int[] {nearestTag.ID};
    }
}
