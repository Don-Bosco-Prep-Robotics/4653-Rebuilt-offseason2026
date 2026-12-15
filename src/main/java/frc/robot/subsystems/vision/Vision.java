package frc.robot.subsystems.vision;

import java.util.function.Consumer;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.drive.SwerveDriveSubsystem;

public class Vision extends SubsystemBase{
    
    public final VisionIO.VisionIOInputs inputs;
    public final VisionIO io;
    public final VisionConsumer visionConsumer;
    Pose2d lastpose = Pose2d.kZero;
    

    public Vision(VisionIO io, VisionConsumer visionConsumer){
        this.io = io;
        this.inputs = new VisionIO.VisionIOInputs();
        this.visionConsumer = visionConsumer;
    }

    @Override
    public void periodic(){
        io.updateInputs(inputs);
        Logger.recordOutput("Limelight Pose", inputs.visionPose);
        visionConsumer.accept(inputs.visionPose, inputs.timeStamp);

    }
    @FunctionalInterface
    public static interface VisionConsumer {
        public void accept(
                Pose2d visionRobotPoseMeters, double timestampSecond);
    }
}