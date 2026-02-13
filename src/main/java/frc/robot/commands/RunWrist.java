package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;

import frc.robot.subsystems.Wrist;

public class RunWrist extends Command {
  private final Wrist mWrist;
  //private final boolean mIsUp;
  private final CommandJoystick mJoystick;

  public RunWrist(Wrist wrist, CommandJoystick joystick) {
    mWrist = wrist;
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
    double speed = mJoystick.getX() / 5;
    mWrist.RunWrist(speed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

