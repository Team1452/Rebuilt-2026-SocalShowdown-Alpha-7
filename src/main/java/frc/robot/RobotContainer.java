// Copyright (c) 2021-2025 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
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

import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;

public class RobotContainer {
  // Subsystems
  private final Drive drive;

  // Controller
  private final Gamepad controller = new Gamepad(0);
  private final CommandGenericHID fightBox = new CommandGenericHID(1);

  // Choreo autonomous factory and dashboard chooser
 private final AutoFactory autoFactory;
  private final LoggedNetworkChooser<Command> autoChooser;

  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    // Choreo supplies trajectory samples to Drive.followTrajectory().
    // The true setting enables automatic red-alliance flipping.
    autoFactory =
       new AutoFactory(
            drive::getPose,
            drive::setPose,
            drive::followTrajectory,
            true,
            drive);

    autoChooser = new LoggedNetworkChooser<>("Auto Choices");

    // This name must match a Choreo trajectory deployed in src/main/deploy/choreo.
    autoChooser.addDefault("citrus left", autoFactory.trajectoryCmd("citrusleft"));

    autoChooser.addDefault("testpath", autoFactory.trajectoryCmd("hello"));
    // Set up SysId routines
    autoChooser.add(
        "Drive Wheel Radius Characterization",
        DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.add(
        "Drive Simple FF Characterization",
        DriveCommands.feedforwardCharacterization(drive));
    autoChooser.add(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add(
        "Drive SysId (Dynamic Forward)",
        drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Dynamic Reverse)",
        drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));

    configureButtonBindings();
  }

  private void configureButtonBindings() {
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
    Trigger leftTrigger = new Trigger(() -> controller.getLeftTrigger() > 0.5);
    Trigger rightTrigger = new Trigger(() -> controller.getRightTrigger() > 0.5);

    // Default command: normal field-relative joystick driving.
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    rightStickButton.onTrue(
        Commands.runOnce(
                () ->
                    drive.setPose(
                        new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO)),
                drive)
            .ignoringDisable(true));

    // Keep the existing optional mechanism/button bindings commented out here.
  }

  /** Returns the autonomous command selected on the dashboard. */
  public Command getAutonomousCommand() {
    Command selected = autoChooser.getSelected();
    return selected != null ? selected : Commands.none();
  }
}
