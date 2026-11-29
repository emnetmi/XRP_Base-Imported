// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.command2.Command; //v2 core class representing a single robot action (such as spinning a motor or driving to a point).
import org.wpilib.command2.Commands; // v2 This is a static utility class filled with factory methods for creating inline commands and command groups without needing to subclass 
// import frc.robot.commands.AutonomousTime;
//physical component libaries and dashboard libaries are needed
import frc.robot.commands.ArcadeDrive; // Two inputs (forward/backward and left/right) vs a swerve
import org.wpilib.xrp.XRPOnBoardIO;
import org.wpilib.command2.button.CommandXboxController; //import org.wpilib.command2.button.CommandPS4Controller;
import org.wpilib.command2.button.Trigger;
//Tunables (org.wpilib.tunable.Tunables) is WPILib 2027's factory class for creating live-editable 
// dashboard values (numbers, booleans, strings, and PID gains) that you can adjust while your robot is running
// —without having to recompile and redeploy your code.
import org.wpilib.tunable.Tunables; //v2026 import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.tunable.Selectable; //v2026 import org.wpilib.smartdashboard.SendableChooser;
//import org.wpilib.telemetry.Telemetry; 
// all subsystems referenced here must be included
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import org.wpilib.math.util.MathUtil;
//remove v2026 imports
// import org.wpilib.command2.InstantCommand;
//import org.wpilib.command2.PrintCommand;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final Drivetrain m_drivetrain = new Drivetrain();
  private final XRPOnBoardIO m_onboardIO = new XRPOnBoardIO();
  private final Arm m_arm = new Arm();

  // Assumes a gamepad plugged into channel 0
  private final CommandXboxController m_controller = new CommandXboxController(0);

  // Create Dashboard chooser for autonomous routines, convert from  v2026 SendableChooser to Selectable
  private final Selectable<Command> m_chooser = new Selectable<>();
  // later...  m_chooser.addDefaultOption(...) Telemetry.log("Auto Choices", m_chooser)

  /** The container for the robot. Contains subsystems, OI devices, and commands. 
   * Chief Delphi agree that RobotContainer is where all individual subsystems (or Mechanism objects in Commands v3) 
   * and input devices (like CommandXboxController or CommandGamepad)
   *  should be declared and constructed. 
   * Keeping all hardware instances in one place prevents 
   * accidental duplicate objects that fight over the same motor ports or sensors
  */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();
  }

  private void configureButtonBindings() {
    // Default command is arcade drive. This will run unless another command
    // is scheduled over it. THIS MEANS THAT THE ARCADE DRIVE COMMAND WILL RUN WHENEVER NO OTHER COMMAND IS RUNNING, 
    // AND IT WILL STOP WHEN ANOTHER COMMAND IS SCHEDULED.

    m_drivetrain.setDefaultCommand(
        //A deadband is a small "ignore zone" around the center (0.0) of a joystick axis where tiny accidental movements
        //  or spring drift are treated as zero so your robot doesn't creep forward or turn on its own when you let go of the stick.
        // 2026v: 0.4 is a very large deadband—most controllers only need 0.05 to 0.10 unless your sticks have heavy drift
        new ArcadeDrive(
            m_drivetrain,
            () -> {
              double forward = -MathUtil.applyDeadband(m_controller.getRightY(), 0.05);
              // Block forward motion if closer than 0.20 m, but still allow reversing (forward < 0)
              if (m_drivetrain.getRangefinderDistanceMeters() < 0.20 && forward > 0) {
               return 0.0;
             }
             return forward;
            },
            () -> -MathUtil.applyDeadband(m_controller.getLeftX(), 0.05)));

   // Set up autonomous options
   // First String = label shown on dashboard, 
   // Second Argument D= value returned by getSelected(), in this case the auto
   // command that you want to run
    m_chooser.addDefault("Auto Wave",Commands.print("Wave Command HERE"));
    m_chooser.add("Auto Dance", Commands.print("Dance Command HERE"));
    m_chooser.add("Auto Spin", Commands.print("Spin Command HERE"));

  // Publish chooser to Elastic / dashboard
    Tunables.publish("Auto Choices", m_chooser);

    // Example of how to use the onboard IO - binds actions to take when the onboard button is pressed or released. 
    //  The onboard IO is on the XRP 
    Trigger userButton = new Trigger(m_onboardIO::getUserButtonPressed);
    userButton
        //.onTrue(new PrintCommand("USER Button Pressed")) Use Commands.print(...) in place of new PrintCommand(...).
        .onTrue(Commands.print("USER Button Pressed"))
        .onFalse(Commands.print("USER Button Released"));

    // Example of how to map actions based on controller input.
    //  previously this was "user buttons" on the controller,
    //  but now we can use the controller's built-in triggers to
    //  bind actions to button presses.
    m_controller.a() //Replace new InstantCommand(...) with the subsystem's built-in runOnce(...) factory:
        .onTrue(m_arm.runOnce(() -> m_arm.setAngle(45.0)))
        .onFalse(m_arm.runOnce(() -> m_arm.setAngle(0.0)));

    m_controller.b()
        .onTrue(m_arm.runOnce(() -> m_arm.setAngle(90.0)))
        .onFalse(m_arm.runOnce(() -> m_arm.setAngle(0.0)));

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return m_chooser.getSelected();
  }
}     
