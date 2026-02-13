package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Wrist;


public class PIDElevator extends Command {
  private final Elevator mElevator;
  //private final boolean mIsUp;
  private final double mposition;
  private final Wrist mWrist;

  public PIDElevator(Elevator elevator, double position, Wrist wrist) {
    mElevator = elevator;
    mposition = position;
    mWrist = wrist;

    addRequirements(mElevator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    //mWrist.setPistonsState(mIsUp);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (mWrist.GetEncoderPosition() > 20){
      mElevator.PIDElevator(mposition);
    }
    else {
      mElevator.RunElevator(0);
    }
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mElevator.RunElevator(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
