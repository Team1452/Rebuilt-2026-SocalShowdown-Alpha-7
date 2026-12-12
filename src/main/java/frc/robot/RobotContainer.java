// Copyright (c) 2021-2025 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Mult;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.Gamepad.Button;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.MultiCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.LED.AnimationType;
import frc.robot.subsystems.LED.LEDSubsystem;
//import frc.robot.subsystems.CANdleExample;
import frc.robot.subsystems.Hood;
import frc.robot.subsystems.Indexer;
import frc.robot.subsystems.Intake;
import org.wpilib.math.util.Units;

import java.util.List;

import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
//   private final Vision vision;
//   private final Intake intake = new Intake();
//   private final Shooter shooter = new Shooter();
//   private final Indexer indexer = new Indexer();
//   private final Hood hood = new Hood();


  // Controller
  private final Gamepad controller = new Gamepad(0);
  private final CommandGenericHID fightBox = new CommandGenericHID(1);

  // Dashboard inputs
  private final LoggedNetworkChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        // vision =
        //     new Vision(
        //         drive::addVisionMeasurement,
        //         new VisionIOLimelight(VisionConstants.camera0Name, drive::getRotation),
        //         new VisionIOLimelight(VisionConstants.camera1Name, drive::getRotation)
        //         );

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark swerve
        // template) can be freely intermixed to support alternative hardware arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        //     new Drive(
        //         new GyroIOPigeon2(),
        //         new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        //         new ModuleIOTalonFXS(TunerConstants.FrontRight),
        //         new ModuleIOTalonFXS(TunerConstants.BackLeft),
        //         new ModuleIOTalonFXS(TunerConstants.BackRight));

        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

        // vision =
        //     new Vision(
        //         drive::addVisionMeasurement,
        //         new VisionIOPhotonVisionSim(VisionConstants.camera0Name, VisionConstants.robotToCamera0, drive::getPose));
                //new VisionIOPhotonVisionSim(VisionConstants.camera1Name, VisionConstants.robotToCamera1, drive::getPose));

        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});

        // vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {}, new VisionIO() {}, new VisionIO() {});

        break;
    }
  
    // NamedCommands.registerCommand("AutoLock", DriveCommands.centerOnHopperCommand(drive, () -> 0.0, () -> 0.0));

    // NamedCommands.registerCommand("Shoot", MultiCommands.autoShootCommand(indexer, shooter, drive, hood, 4));

    // NamedCommands.registerCommand("Shoot7s", MultiCommands.autoShootCommand(indexer, shooter, drive, hood, 6));


    // NamedCommands.registerCommand("zeroposition", intake.homeRotatorCommand());
    // NamedCommands.registerCommand("ShootingAnywhere", shooter.interpolatedShootingCommand(drive).until(shooter.isAtSpeed(2)));

    // NamedCommands.registerCommand("IntakeDeploy", MultiCommands.autoIntakeCommand(intake, 5));

    // NamedCommands.registerCommand("IntakeRetract", intake.retractIntake());

    // NamedCommands.registerCommand("Jiggle", intake.JIGGLE());

    // NamedCommands.registerCommand("TrenchMode", Commands.sequence(MultiCommands.goingUnder(intake, hood), Commands.waitSeconds(1)));

    // Set up auto routines
 autoChooser = new LoggedNetworkChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

 
//autoChooser = new LoggedNetworkChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

 //AutoBuilder.buildAutoChooser();
  //returned a SendableChooser previously — Selectable doesn't
// accept one directly, so you likely need to populate options manually, or check whether
// PathPlannerLib's AutoBuilder has an alpha-7-compatible overload. I can't confirm this without
// seeing PathPlanner's updated API, so flag this one specifically if it errors.
// Tunables.publish("Auto Choices", autoChooser);

        // Record runtime mode and which Vision implementation was created for debugging
        //Logger.recordOutput("Robot/Mode", Constants.currentMode.toString());
        //if (vision != null) {
          //  Logger.recordOutput("Robot/VisionImpl", vision.getClass().getSimpleName());
        //}

        autoChooser.add("citrus left", new PathPlannerAuto("citrus left"));


       
        

    // Set up SysId routines
    autoChooser.add(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.add(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.add(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));


    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link Gamepad}), and then passing it to a {@link
   * org.wpilib.command2.button.JoystickButton}.
   *
   * <p>NOTE: {@link Gamepad} exposes generic face-button names (South/East/West/North) rather than
   * Xbox-specific A/B/X/Y labels, since it isn't brand-specific. On a standard Xbox layout the
   * physical mapping is A=South (bottom), B=East (right), X=West (left), Y=North (top) -- that's
   * the mapping used below, not a guess based on the label text alone. {@link Gamepad} also has no
   * Trigger-returning convenience methods like the old CommandXboxController did, so each binding
   * below is wrapped in an explicit {@link Trigger} around the raw button/axis getter.
   */
  private void configureButtonBindings() {
    // Trigger wrappers for Gamepad buttons (Gamepad only exposes raw getters, not Triggers)
    Trigger aButton = new Trigger(controller::getFaceDownButton); // Xbox A
    Trigger bButton = new Trigger(controller::getFaceRightButton); // Xbox B
    Trigger xButton = new Trigger(controller::getFaceLeftButton); // Xbox X
    Trigger yButton = new Trigger(controller::getFaceUpButton); // Xbox Y
    Trigger leftBumper = new Trigger(controller::getLeftBumperButton);
    Trigger rightBumper = new Trigger(controller::getRightBumperButton);
    Trigger rightStickButton = new Trigger(controller::getRightStickButton);
    Trigger povUp = new Trigger(controller::getDpadUpButton);
    Trigger povLeft = new Trigger(controller::getDpadLeftButton);
    Trigger povRight = new Trigger(controller::getDpadRightButton);
    // Default threshold of 0.5, matching CommandXboxController's old leftTrigger()/rightTrigger()
    Trigger leftTrigger = new Trigger(() -> controller.getLeftTrigger() > 0.5);
    Trigger rightTrigger = new Trigger(() -> controller.getRightTrigger() > 0.5);

    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));
    
    rightStickButton
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO)),
                    drive)
                .ignoringDisable(true));

    
    // shooter power control
//     //fightBox.button(1).onTrue(shooter.incrementPowerCommand(40));
//     povRight.onTrue(shooter.incrementPowerCommand(1));
//     povLeft.onTrue(shooter.incrementPowerCommand(-1));

//     // rotate intake in
//     rightBumper.onTrue(Commands.sequence(intake.setSuckerCommand(0), intake.setRotatorCommand(0.3))).onFalse(intake.setRotatorCommand(0));

//     // rotate intake out
//     leftBumper.onTrue(Commands.sequence(intake.setSuckerCommand(0), intake.setRotatorCommand(-0.3))).onFalse(intake.setRotatorCommand(0));

//     // suck in
//      //aButton.onTrue(intake.setSuckerCommand(0.8)).onFalse(intake.setSuckerCommand(0));
     
//     aButton.whileTrue(
//         Commands.parallel(
//              shooter.interpolatedShootingCommand(drive), 
//             hood.autoHood(drive),
//             intake.JIGGLE()
//             ));


//     fightBox.button(6).onTrue(intake.setSuckerCommand(-0.4)).onFalse(intake.setSuckerCommand(0));
//    yButton.onTrue(intake.homeRotatorCommand());

//     // zeroing
//     fightBox
//         .button(9)
//         .onTrue(intake.setRotatorPosition(70));
//     fightBox
//         .button(10)
//         .onTrue(intake.zeroCommand());

//     // spindexerr
//      rightTrigger.onTrue(indexer.activatePorknado(-0.4, 0.7)).onFalse(indexer.activatePorknado(0, 0));

//     // lock on hopper
//     leftTrigger.whileTrue(
//         Commands.parallel(
//             shooter.interpolatedShootingCommand(drive), 
//             hood.autoHood(drive),
//             DriveCommands.centerOnHopperCommand(drive, () -> -controller.getLeftY(), () -> -controller.getLeftX()),
//             intake.JIGGLE()
//             ));

//     //povUp.whileTrue(DriveCommands.centerOnHopperCommand(drive, () -> -controller.getLeftY(), () -> -controller.getLeftX()));

//     leftTrigger.whileFalse(shooter.IBegTheeStop());

//     // intake stuff that Jiggles
//     fightBox.button(4).whileTrue(intake.JIGGLE());
//     fightBox.button(6).whileTrue(intake.JIGGLEHARD());
//      //
//     fightBox.button(1).onTrue(Commands.sequence(intake.setSuckerCommand(0), intake.setRotatorCommand(0.3))).onFalse(intake.setRotatorCommand(0));
//     fightBox.button(2).onTrue(Commands.sequence(intake.setSuckerCommand(0), intake.setRotatorCommand(-0.3))).onFalse(intake.setRotatorCommand(0));


// //revert this for vomit

//       //makes shooter go backwords
//     //leftBumper.whileTrue(shooter.setRampPowerCommand(-30));
//     // makes intakego backwards
//     //rightBumper.whileTrue(intake.setSuckerCommand(-0.5)); 
     

//     //deploys and retracts intake
//     xButton.onTrue(intake.deployIntake());
//     bButton.onTrue(intake.retractIntake());
    
//     povUp.whileTrue(Commands.parallel(shooter.interpolatedPassingCommand(drive), hood.autoHood(drive)));
//     povUp.onFalse(shooter.IBegTheeStop());

//     // hood stuff
//     //povUp.onTrue(hood.up()).onFalse(hood.neutralCommand());
//     //povDown.onTrue(hood.down()).onFalse(hood.neutralCommand());

//     // trench mode
//     //fightBox.button(4).onTrue(shooter.IBegTheeStop());
//     fightBox.button(3).onTrue(MultiCommands.goingUnder(intake, hood));


//already commented beforehand
    //fightBox.button(1).onTrue(DriveCommands.trenchRunnerLeft(drive));
    //fightBox.button(2).onTrue(DriveCommands.trenchRunnerRight(drive));


    //fightBox.button(3).onTrue(shooter.IBegTheeStop());
    //fightBox.button(4).onTrue(hood.setPositionCommand(-0.365));
    //fightBox.button(5).toggleOnTrue(Commands.parallel(shooter.interpolatedShootingCommand(drive), hood.autoHood(drive)));

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
 //return Commands.sequence(autoChooser.getSelected(), MultiCommands.stopping(shooter, indexer, intake));
  return Commands.sequence(autoChooser.getSelected());
  }

}