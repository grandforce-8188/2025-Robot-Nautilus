
// package frc.robot.commands;

// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.subsystems.Climber;

// public class RunClimber extends Command {
//   private final Climber mClimber;
//   //private final boolean mIsUp;
//   private final double mSpeed;

//   public RunClimber(Climber Climber, double speed) {
//     mClimber = Climber;
//     mSpeed = speed;

//     addRequirements(mClimber);
//   }

//   // Called when the command is initially scheduled.
//   @Override
//   public void initialize() {
//     //mWrist.setPistonsState(mIsUp);
//   }

//   // Called every time the scheduler runs while the command is scheduled.
//   @Override
//   public void execute() {
//     mClimber.RunClimber(mSpeed);
//   }

//   // Called once the command ends or is interrupted.
//   @Override
//   public void end(boolean interrupted) {}

//   // Returns true when the command should end.
//   @Override
//   public boolean isFinished() {
//     return false;
//   }
// }
