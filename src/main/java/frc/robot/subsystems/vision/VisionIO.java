package frc.robot.subsystems.vision;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public interface VisionIO {
    public class VisionIOInputs {
        double timeStamp;
        Pose2d visionPose;
        Rotation2d robotRotation;
    }

    public default void updateInputs(VisionIOInputs inputs){}
}