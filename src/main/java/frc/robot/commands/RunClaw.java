
package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Claw;

public class RunClaw extends Command {
  private final Claw mClaw;
  //private final boolean mIsUp;
  private final double mSpeed;

  //these are the variables for the beam break logic code
  boolean prevBeamState = false;
  boolean noRunSpinnyThing = false;

  public RunClaw(Claw claw, double speed) {
    mClaw = claw;
    mSpeed = speed;
    addRequirements(mClaw);
  }
  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    noRunSpinnyThing = false;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    //this idiot code is written by Torin, supposed to make sure that coral
    //is all the way without pooping itself

    if((mClaw.getBeamBreak() != prevBeamState) && (prevBeamState == true)){
      noRunSpinnyThing = true;
      mClaw.RunClaw(-1);
    }
    if(noRunSpinnyThing == false){
      mClaw.RunClaw(mSpeed);
    }
    else{
      mClaw.RunClaw(0);
    }
    System.out.println(noRunSpinnyThing);
    prevBeamState = mClaw.getBeamBreak();
    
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

