package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.subsystems.Wrist
;

public class PIDWrist extends Command {
  private final Wrist mWrist;
  //private final boolean mIsUp;
  private final double mposition;
  private final CommandJoystick mJoystick;

  public PIDWrist(Wrist wrist, double position, CommandJoystick joystick) {
    mWrist = wrist;
    mposition = position;
    mJoystick = joystick;

    addRequirements(mWrist);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    //mWrist.setPistonsState(mIsUp);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (mWrist.GetEncoderPosition() == 0){
      double speed = mJoystick.getX() /5;
      mWrist.RunWrist(speed);
    }
    else{
      //run as normal 
      mWrist.PIDMoveWrist(mposition);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    mWrist.RunWrist(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

