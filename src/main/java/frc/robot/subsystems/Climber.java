// package frc.robot.subsystems;

// import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
// import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
// import com.ctre.phoenix6.configs.TalonFXConfiguration;
// import com.ctre.phoenix6.controls.DutyCycleOut;
// import com.ctre.phoenix6.controls.StrictFollower;
// import com.ctre.phoenix6.hardware.TalonFX;
// import com.ctre.phoenix6.signals.NeutralModeValue;

// import edu.wpi.first.math.controller.PIDController;
// import edu.wpi.first.wpilibj.DoubleSolenoid;
// import edu.wpi.first.wpilibj.DoubleSolenoid.Value;
// import edu.wpi.first.wpilibj.PneumaticsModuleType;
// import edu.wpi.first.wpilibj2.command.SubsystemBase;
// // import com.revrobotics.CANSparkMax;
// // import com.revrobotics.RelativeEncoder;
// // import com.revrobotics.CANSparkBase.IdleMode;
// // import com.revrobotics.CANSparkLowLevel.MotorType;
// import frc.robot.Constants;

// public class Climber extends SubsystemBase {

//   //private final CANSparkMax mClimber = new CANSparkMax(Constants.ClimberID, MotorType.kBrushless);

//   private final TalonFX mClimber = new TalonFX(67, "CTREDevicesCanivore");

//   private final CurrentLimitsConfigs currentLimits = new CurrentLimitsConfigs();

//   private final OpenLoopRampsConfigs rampRate = new OpenLoopRampsConfigs();

//   private final DutyCycleOut turnDutyCycle = new DutyCycleOut(0);

//   public Climber() {

//     // mClimber.setIdleMode(IdleMode.kBrake);
//     // mClimber.setSmartCurrentLimit(Constants.currentLimit);

//     mClimber.setNeutralMode(NeutralModeValue.Brake);

//     currentLimits.withSupplyCurrentLimit(Constants.currentLimit);
//     currentLimits.withSupplyCurrentLimitEnable(true);
//     currentLimits.withStatorCurrentLimit(Constants.currentLimit);
//     currentLimits.withStatorCurrentLimitEnable(true);
//     rampRate.withDutyCycleOpenLoopRampPeriod(0.2); 

//     mClimber.getConfigurator().apply(currentLimits);
//     mClimber.getConfigurator().apply(rampRate);
    
//   }

//   @Override
//   public void periodic() {
//   }

//   public void RunClimber(double speed) {

//    mClimber.set(speed);
    
//   }
// }