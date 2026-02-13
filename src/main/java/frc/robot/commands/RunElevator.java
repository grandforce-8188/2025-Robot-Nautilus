package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import frc.robot.subsystems.Elevator;

public class RunElevator extends Command {
  private final Elevator mElevator;
  //private final boolean mIsUp;
  private final CommandJoystick mJoystick; 

  public RunElevator(Elevator elevator, CommandJoystick joystick) {
    mElevator = elevator;
    mJoystick = joystick;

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
    double speed = mJoystick.getY() / 5;
    mElevator.RunElevator(speed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    //mElevator.RunElevator(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
