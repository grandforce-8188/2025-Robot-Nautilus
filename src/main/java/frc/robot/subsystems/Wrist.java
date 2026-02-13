
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.DigitalInput;


import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.I2C;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

// import com.revrobotics.ColorSensorV3;
// import com.revrobotics.RelativeEncoder;
// import com.revrobotics.CANSparkBase.IdleMode;
// import com.revrobotics.CANSparkLowLevel.MotorType;
import frc.robot.Constants;
import frc.robot.MiniPID;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.util.Color;


public class Wrist extends SubsystemBase {

   
    private final TalonFX mWrist = new TalonFX(34);

    private final CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();

    private final OpenLoopRampsConfigs rampRate = new OpenLoopRampsConfigs();

    private final CANcoder mEncoder = new CANcoder(33);
    
    double kP = 0.010; 
    double kI = 0.0;
    double kD = 0.0;

    double PIDSpeed;

    double upperLimit = 81;
    double lowerLimit = -8.7;

    private final MiniPID mPID = new MiniPID(kP, kI, kD);
 
    public Wrist() {
    mWrist.setNeutralMode(NeutralModeValue.Brake);

    currentLimits.withSupplyCurrentLimit(Constants.currentLimit);
    currentLimits.withSupplyCurrentLimitEnable(true);
    currentLimits.withStatorCurrentLimit(Constants.currentLimit);
    currentLimits.withStatorCurrentLimitEnable(true);
    rampRate.withDutyCycleOpenLoopRampPeriod(0.5); 

    mWrist.getConfigurator().apply(currentLimits);
    mWrist.getConfigurator().apply(rampRate);

    
    

  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Wrist position", GetEncoderPosition());
  }

  // run the claw based upon separate speeds, so we can run it anyway we want to
  public void RunWrist(double speed) {
    mWrist.set(speed);
  }

  public double GetEncoderPosition(){
    // position = mEncoder.getAbsolutePosition();
    var position = mEncoder.getAbsolutePosition();
    double adjustedPos = ((position.getValueAsDouble() * 360.0)-143.9) * -1;
    SmartDashboard.putNumber("arm position", adjustedPos);
    
    return adjustedPos;
  }

  public void PIDMoveWrist(double position){
    if (position > upperLimit){
      position = upperLimit;
    }
    if (position < lowerLimit){
      position = lowerLimit;
    }

    
    PIDSpeed = 0;
    
    PIDSpeed = mPID.getOutput(GetEncoderPosition(), position);
    SmartDashboard.putNumber("Wrist PID commanded speed", PIDSpeed);
    SmartDashboard.putNumber("wrist Commanded position", position);
    //System.out.println(PIDSpeed);

    if (PIDSpeed > 0.8){
      PIDSpeed = 0.8;
    }
    if (PIDSpeed < -0.8){
      PIDSpeed = -0.8;
    }

    

    double lowerError = lowerLimit - GetEncoderPosition();
    double upperError = upperLimit - GetEncoderPosition();

    double lowerErrorSpeed = lowerError * 0.025;
    double upperErrorSpeed = upperError * 0.025;



    if (PIDSpeed < 0){
      if (PIDSpeed < lowerErrorSpeed){
        PIDSpeed = lowerErrorSpeed;
      }
    }

    else if (PIDSpeed > 0){
      if (PIDSpeed > upperErrorSpeed){
        PIDSpeed = upperErrorSpeed;
      }
    }   

    mWrist.set(-PIDSpeed);
  }
}

