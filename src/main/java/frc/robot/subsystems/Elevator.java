
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
// import com.revrobotics.CANSparkMax;
// import com.revrobotics.RelativeEncoder;
// import com.revrobotics.CANSparkBase.IdleMode;
// import com.revrobotics.CANSparkLowLevel.MotorType;
import frc.robot.MiniPID;
import frc.robot.Constants;

public class Elevator extends SubsystemBase {

  //private final CANSparkMax mElevator = new CANSparkMax(Constants.ElevatorID, MotorType.kBrushless);

  private final TalonFX mLeader = new TalonFX(31, "CTREDevicesCanivore");

  private final TalonFX mFollower = new TalonFX(32, "CTREDevicesCanivore");

  private final CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();

  private final OpenLoopRampsConfigs rampRate = new OpenLoopRampsConfigs();  
  double kP = 0.0001; 
  double kI = 0.0000002;
  double kD = 0.0001;

  double bottomLimit = -7551;
  double topLimit = 27500;

  private final MiniPID mPID = new MiniPID(kP, kI, kD);

  public Elevator() {

    // mElevator.setIdleMode(IdleMode.kBrake);
    // mElevator.setSmartCurrentLimit(Constants.currentLimit);

    mLeader.setNeutralMode(NeutralModeValue.Brake);
    mFollower.setNeutralMode(NeutralModeValue.Brake);

    currentLimits.withSupplyCurrentLimit(Constants.currentLimit);
    currentLimits.withSupplyCurrentLimitEnable(true);
    currentLimits.withStatorCurrentLimit(Constants.currentLimit);
    currentLimits.withStatorCurrentLimitEnable(true);
    rampRate.withDutyCycleOpenLoopRampPeriod(0.5); 

    mLeader.getConfigurator().apply(currentLimits);
    mLeader.getConfigurator().apply(rampRate);

    mFollower.setInverted(true);

    mFollower.getConfigurator().apply(currentLimits);
    mFollower.getConfigurator().apply(rampRate);
    mFollower.setControl(new StrictFollower(mLeader.getDeviceID()));
    
    //this zeros the elevator
    //mLeader.setPosition(-6050/360);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elevator Position", GetEncoderPosition());
  }

  // public void zeroEncoder(){
  //   mLeader.setPosition(0);
  // }

  public double GetEncoderPosition(){
    var position = mLeader.getPosition();
    double adjustedPos = (position.getValueAsDouble() * 360.0) + 79.7167;
    adjustedPos = -adjustedPos;
    SmartDashboard.putNumber("elevator position", adjustedPos);
    
    return adjustedPos;
  }

  public void PIDElevator(double goalPosition){
    //stupidity control: if Torin The Grand Idiot gives it a value it shouldn't go to, make sure it won't:
    if (goalPosition < bottomLimit) {
        goalPosition = bottomLimit;
    }
    if (goalPosition > topLimit){
        goalPosition = topLimit;
    }

    double currentPos = GetEncoderPosition();

    double pidValue = mPID.getOutput(currentPos, goalPosition);

    if (pidValue > 0.5){
      pidValue = 0.5;
    }
    if (pidValue < -0.5){
      pidValue = -0.5;
    }

    //pidValue is backwards after doing all this^ so we negate it
    pidValue = -pidValue;

    System.out.println("pidValue: " + pidValue);

    RunElevator(pidValue);
}

  public void RunElevator(double speed) {

    //NEGATIVE IS UP, POSITIVE IS DOWN!!!

    // turnDutyCycle.Output = speed;
    // turnDutyCycle.EnableFOC = true;
    // mElevator.setControl(turnDutyCycle);
    double bottomError = bottomLimit - GetEncoderPosition();
    double topError = topLimit - GetEncoderPosition();

    double bottomSpeed = Math.abs(bottomError / 10000);
    double topSpeed = Math.abs(topError / 10000);
    topSpeed = -topSpeed;

    if (bottomSpeed < speed){
      speed = bottomSpeed;
    }
    if (topSpeed > speed){
      speed = topSpeed;
    }

    mLeader.set(speed);
    
  }
}
