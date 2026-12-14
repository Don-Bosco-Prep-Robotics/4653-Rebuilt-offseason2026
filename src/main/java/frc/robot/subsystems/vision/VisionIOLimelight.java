package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.utils.LimelightHelpers;

public class VisionIOLimelight implements VisionIO {

    public NetworkTable limelight;
    Pose2d lastpose = Pose2d.kZero;
    
    public VisionIOLimelight(){
        limelight = NetworkTableInstance.getDefault().getTable("limelight");
        // LimelightHelpers.setCameraPose_RobotSpace("limelight", 0, 0, 0, 0, 0, 0);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs){
        // LimelightHelpers.SetRobotOrientation("limelight", RobotState.getInstance().getRotation().getDegrees(), 0, 0, 0, 0, 0);

        // if(LimelightHelpers.getBotPose2d_wpiBlue("limelight" )!= lastpose){
        //     inputs.visionPose = LimelightHelpers.getBotPose2d_wpiBlue("limelight");
        //     inputs.timeStamp = Timer.getTimestamp();
        // } else {
        //     inputs.visionPose = null;
        // }
        if(LimelightHelpers.getTargetCount("limelight")>0){
            inputs.visionPose = LimelightHelpers.getBotPose2d_wpiBlue("limelight");
            inputs.timeStamp = Timer.getTimestamp(); //TODO - fix this to remove latency
        }

        
    }
}