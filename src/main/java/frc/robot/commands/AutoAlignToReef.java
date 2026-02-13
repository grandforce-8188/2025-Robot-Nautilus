package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.Swerve;

public class AutoAlignToReef extends Command {
    private PIDController sideController, distanceController, rotController;
    private boolean isRightScore;
    private boolean isAlgae;
    private Timer dontSeeTagTimer, stopTimer;
    private double tagID = -1;
    private Swerve drivebase;
    double rightGoal, leftGoal, distanceGoal, rotationGoal;
    private final double pValue, iValue, dValue;

    public AutoAlignToReef(boolean isRightScore, boolean isAlgae, Swerve drivebase) {
        pValue = 0.1;
        iValue = 0;
        dValue = 0;
        
        sideController = new PIDController(3, iValue, dValue);
        distanceController = new PIDController(3, iValue, dValue);
        rotController = new PIDController(pValue, iValue, dValue);
        // oldGsideController = new PIDController(pValue, iValue, dValue);
        // oldGdistanceController = new PIDController(pValue, iValue, dValue);
        // oldGrotController = new PIDController(pValue, iValue, dValue);
        this.isRightScore = isRightScore;
        this.isAlgae = isAlgae;
        this.drivebase = drivebase;
        
        addRequirements(drivebase);
    }   
    @Override
    public void initialize() {
        // this.stopTimer = new Timer();
        // this.stopTimer.start();

        rotController.setSetpoint(0);
        rotController.setTolerance(1);

        sideController.setSetpoint(1);
        sideController.setTolerance(1);

        distanceController.setSetpoint(-0.47277);
        distanceController.setTolerance(1);

        // oldGrotController.setSetpoint(1);
        // oldGrotController.setTolerance(1);

        // oldGsideController.setSetpoint(1);
        // oldGsideController.setTolerance(1);

        // oldGdistanceController.setSetpoint(1);
        // oldGdistanceController.setTolerance(1);

        NetworkTableInstance.getDefault().getTable("limelight-oldg").getEntry("pipeline").setNumber(1);
        NetworkTableInstance.getDefault().getTable("limelight-three").getEntry("pipeline").setNumber(1);
        // NetworkTableInstance.getDefault().getTable("newg").getEntry("getpipe").setNumber(1);


        if (LimelightHelpers.getTV("limelight-oldg")) {
            tagID = LimelightHelpers.getFiducialID("limelight-oldg");
        }
        if (LimelightHelpers.getTV("limelight-three")) {
            tagID = LimelightHelpers.getFiducialID("limelight-three");
        }

        rightGoal = -0.07;
        leftGoal = 0.28; 
        distanceGoal = 0;
        rotationGoal = 0;



    }

    public void execute() {

        //Limelight forward back tz value
        //Limelight side to side tx value
        //Limelight rotation ry value

        // double[] oldGPositions = LimelightHelpers.getBotPose_TargetSpace("oldg");
        double[] oldGPositions = NetworkTableInstance.getDefault().getTable("limelight-oldg").getEntry("botpose_targetspace").getDoubleArray(new double[6]);
        double[] threePositions = NetworkTableInstance.getDefault().getTable("limelight-three").getEntry("botpose_targetspace").getDoubleArray(new double[6]);
        

        //intialize the positions 
        double distancePosition;
        double sidePosition;
        double rotationPosition;

        // this code is supposed to disregard the average if one of the limelight values is useless (it doesn't see the april tags)
        if(oldGPositions[2] == 0){
            distancePosition = (threePositions[2]);
            sidePosition = (threePositions[0]);
            rotationPosition = (threePositions[4]);
        }

        else if(threePositions[4] == 0){
            distancePosition = (oldGPositions[2]);
            sidePosition = (oldGPositions[0]);
            rotationPosition = (oldGPositions[4]);
        }

        // here is the normal code, for if they can both see the april tags
        else{
            distancePosition = (oldGPositions[2] + threePositions[2])/2;
            sidePosition = (oldGPositions[0] + threePositions[0])/2;
            rotationPosition = (oldGPositions[4] + threePositions[4])/2;
        }

        
        //we're just gonna band-aid the undershooting issue here...
        if(rotationPosition != 0){
            rotationPosition -= 5;
        }



        SmartDashboard.putNumber("distancePosition", distancePosition); 
        SmartDashboard.putNumber("sidePosition", sidePosition);
        SmartDashboard.putNumber("rotationPosition", rotationPosition);
        
        //System.out.println("Auto Align");

        double rotSpeed = rotController.calculate(rotationPosition);

        double sideSpeed = 0; 

        double distanceSpeed = 0;

        if(distancePosition != 0){
            distanceSpeed = distanceController.calculate(distancePosition);
        }

        if ((isRightScore) && (!isAlgae)){
            
            sideController.setSetpoint(0.17688);
            if (sidePosition != 0){
                sideSpeed = -sideController.calculate(sidePosition);
            }
            
            drivebase.drive(new Translation2d(distanceSpeed, sideSpeed), -rotSpeed, false, true);

        }

        else if ((!isRightScore) && (!isAlgae)) {
            sideController.setSetpoint(-0.2043);
            if (sidePosition != 0){
                sideSpeed = -sideController.calculate(sidePosition);
            }
            
            drivebase.drive(new Translation2d(distanceSpeed, sideSpeed), -rotSpeed, false, true);
        }

        else if (isAlgae) {
            sideController.setSetpoint(0);
            if(sidePosition != 0){
                sideSpeed = -sideController.calculate(sidePosition);
            }

            drivebase.drive(new Translation2d(distanceSpeed, sideSpeed), -rotSpeed, false, true);
        }
    }


    public void end(boolean interrupted) {
        NetworkTableInstance.getDefault().getTable("limelight-oldg").getEntry("pipeline").setNumber(0);

        NetworkTableInstance.getDefault().getTable("limelight-three").getEntry("pipeline").setNumber(0);
      }

    public boolean isFinished() {
        //Requires the robot to stay in the correct position for 0.03 seconds,
        //as it gets a tag in the camera
        return false;
    }
}

