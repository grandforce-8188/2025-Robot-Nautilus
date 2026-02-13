package frc.robot;

import java.util.function.BooleanSupplier;

import com.fasterxml.jackson.databind.util.Named;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.PIDCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

import frc.robot.autos.*;
//import frc.robot.commands.RunShooterPercent;
import frc.robot.commands.*;
import frc.robot.subsystems.*;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    /* Controllers */
    private final Joystick driver = new Joystick(0);
    
    private final CommandXboxController driveController = new CommandXboxController(0);

    private final CommandJoystick manipulatorJoystick = new CommandJoystick(1);

    private final Elevator elevator = new Elevator();

    private final Claw claw = new Claw();

    private final Wrist wrist = new Wrist();




    /* Drive Controls */
    private final int translationAxis = XboxController.Axis.kLeftY.value;
    private final int strafeAxis = XboxController.Axis.kLeftX.value;
    private final int rotationAxis = XboxController.Axis.kRightX.value;
    private final int rightStickY = XboxController.Axis.kRightY.value;


    public double drivetrainTurn = 0;
    public double drivetrainForward = 0;
    public double drivetrainSideways = 0;

    /* Driver Buttons */
    private final JoystickButton zeroGyro = new JoystickButton(driver, XboxController.Button.kY.value);
    private final JoystickButton robotCentric = new JoystickButton(driver, XboxController.Button.kLeftBumper.value);
    private final JoystickButton robotCentric2 = new JoystickButton(driver, XboxController.Button.kRightBumper.value);


    private final JoystickButton normalTurn = new JoystickButton(driver, XboxController.Button.kLeftBumper.value);


    NetworkTableInstance inst = NetworkTableInstance.getDefault();  
    NetworkTable table = inst.getTable("AutoDrive");
    DoublePublisher translationPub;
    DoublePublisher strafePub;
    DoublePublisher rotatePub;


    /* Subsystems */
    private final Swerve s_Swerve = new Swerve();




    public SendableChooser<Command> autoChooser;
    public RobotContainer() {
        s_Swerve.setDefaultCommand(
            new TeleopSwerve(
                s_Swerve, 
                () -> driver.getRawAxis(translationAxis),
                () -> driver.getRawAxis(strafeAxis),
                () -> -driver.getRawAxis(rotationAxis),               
                () -> (robotCentric.getAsBoolean()),
                HeaidngCorrection()
            )
        );


        elevator.setDefaultCommand(new RunElevator(elevator, manipulatorJoystick));

        claw.setDefaultCommand(new RunClaw(claw, 0));

        wrist.setDefaultCommand(new PIDWrist(wrist, 41, manipulatorJoystick));

        // Configure the button bindings
        configureAutoCommands();
        configureButtonBindings();

        translationPub = table.getDoubleTopic("translation").publish();
        strafePub = table.getDoubleTopic("strafe").publish();
        rotatePub = table.getDoubleTopic("rotate").publish();

        this.autoChooser = AutoBuilder.buildAutoChooser();

        SmartDashboard.putData("Auto Chooser", autoChooser);

        CameraServer.startAutomaticCapture();


        
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
     * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
     */

     private int HeaidngCorrection() {

        var alliance = DriverStation.getAlliance();
                            if (alliance.isPresent()) {
                                
                                if(alliance.get() == DriverStation.Alliance.Red){
                                    SmartDashboard.putBoolean("Alliance", false);
                                  return 1;
                                }else{
                                    SmartDashboard.putBoolean("Alliance", true);
                                  return -1;
                                }
                            }
                            return -1;

        }
    private void configureButtonBindings() {

        //
        zeroGyro.onTrue(new InstantCommand(() -> s_Swerve.zeroHeading()));

        //Intake
        // manipulatorJoystick.button(2).and(elevator.GetEncoderPosition() > 21000).whileTrue(new RunClaw(claw, 1));
        // manipulatorJoystick.button(2).whileTrue(new RunClaw(claw, 1).onlyIf(() -> { return elevator.GetEncoderPosition() > 21000; }));
        manipulatorJoystick.button(2).whileTrue(new RunClawTeleop(claw, 0.5, elevator));

        //Outtake
        manipulatorJoystick.button(1).whileTrue(new RunClaw(claw, -1));

        //manipulatorJoystick.button(9).onTrue(Commands.runOnce(elevator::zeroEncoder, elevator));

        manipulatorJoystick.button(3).whileTrue(new PIDElevator(elevator, 3700, wrist).alongWith(new PIDWrist(wrist, 60, manipulatorJoystick)));

        manipulatorJoystick.button(5).whileTrue(new PIDElevator(elevator, 10000, wrist).alongWith(new PIDWrist(wrist, 60, manipulatorJoystick)));

        manipulatorJoystick.button(12).whileTrue(new PIDElevator(elevator, 3500, wrist).alongWith(new PIDWrist(wrist, 41, manipulatorJoystick)));

        manipulatorJoystick.button(10).whileTrue(new PIDElevator(elevator, 9600, wrist).alongWith(new PIDWrist(wrist, 41, manipulatorJoystick)));

        manipulatorJoystick.button(8).whileTrue(new PIDElevator(elevator, 21000, wrist).alongWith(new PIDWrist(wrist, 30, manipulatorJoystick)));
        manipulatorJoystick.button(11).whileTrue(new PIDElevator(elevator, -5400, wrist));

        manipulatorJoystick.button(6).whileTrue(new PIDWrist(wrist, 40, manipulatorJoystick));

        manipulatorJoystick.button(7).whileTrue(new PIDElevator(elevator, 25000, wrist).alongWith(new PIDWrist(wrist, 81, manipulatorJoystick)));

        driveController.leftTrigger().whileTrue(new AutoAlignToReef(false, false, s_Swerve));
        driveController.rightTrigger().whileTrue(new AutoAlignToReef(true, false, s_Swerve));
        driveController.a().whileTrue(new AutoAlignToReef(false, true, s_Swerve));

        driveController.leftTrigger(.5).whileTrue(new AutoAlignToReef(false, false, s_Swerve));
        driveController.rightTrigger(.5).whileTrue(new AutoAlignToReef(true, false, s_Swerve));


    }

    public void configureAutoCommands(){
        NamedCommands.registerCommand("RunClaw", new RunClaw(claw, 1).withTimeout(1));
        NamedCommands.registerCommand("IntakeCoral", new RunClaw(claw, .5));
        NamedCommands.registerCommand("IntakeAlgae", new RunClaw(claw, -1).withTimeout(5));
        NamedCommands.registerCommand("ElevatorL4", new PIDElevator(elevator, 21000, wrist).alongWith(new PIDWrist(wrist, 30, manipulatorJoystick)));
        NamedCommands.registerCommand("ElevatorL3", new PIDElevator(elevator, 9600, wrist).alongWith(new PIDWrist(wrist, 41, manipulatorJoystick)));
        NamedCommands.registerCommand("ElevatorBarge", new PIDElevator(elevator, 25000, wrist).alongWith(new PIDWrist(wrist, 81, manipulatorJoystick)));
        NamedCommands.registerCommand("AlignRightReef", new AutoAlignToReef(true, false,s_Swerve));
        NamedCommands.registerCommand("AlignLeftReef", new AutoAlignToReef(false, false, s_Swerve));
        NamedCommands.registerCommand("ElevatorDown", new PIDElevator(elevator, -5908, wrist));
        NamedCommands.registerCommand("ElevatorLowerAlgae", new PIDElevator(elevator, 3700, wrist).alongWith(new PIDWrist(wrist, 60, manipulatorJoystick)));
        NamedCommands.registerCommand("ElevatorHigherAlgae", new PIDElevator(elevator, 10000, wrist).alongWith(new PIDWrist(wrist, 60, manipulatorJoystick)));
        NamedCommands.registerCommand("AlignAlgae", new AutoAlignToReef(false, true, s_Swerve));
        NamedCommands.registerCommand("HoldClawPosition", new PIDWrist(wrist, 41, manipulatorJoystick));
        NamedCommands.registerCommand("HoldAlgae", new RunClaw(claw, -.5));
    }   

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // An ExampleCommand will run in autonomous
        //return new exampleAuto(s_Swerve);
        return autoChooser.getSelected();




    }
}
