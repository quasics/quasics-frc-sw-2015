// Copyright (c) 2026, Quasics Robotics and other contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Filesystem;
import org.wpilib.framework.RobotBase;
import org.wpilib.smartdashboard.SendableChooser;
import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.SwerveSubsystem;
import java.io.File;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared.
 *
 * Lots of this is cheerfully lifted from the YAGSL example code.
 *
 * @see
 *     https://github.com/Yet-Another-Software-Suite/YAGSL/blob/main/examples/drivebase_only_2026/src/main/java/frc/robot/RobotContainer.java
 */
public class RobotContainer {
  // Replace with CommandPS4Controller or CommandJoystick if needed
  final CommandXboxController driverXbox = new CommandXboxController(0);

  private final SwerveSubsystem m_drivebase = new SwerveSubsystem(
      new File(Filesystem.getDeployDirectory(), "swerve/krakens"));

  // Establish a Sendable Chooser that will be able to be sent to the
  // SmartDashboard, allowing selection of desired auto
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  /**
   * Convert's driver input into a field-relative ChassisVelocities that is
   * controlled by angular velocity.
   */
  SwerveInputStream driveAngularVelocity =
      SwerveInputStream
          .of(m_drivebase.getSwerveDrive(),
              ()
                  -> driverXbox.getLeftY() * -1,
              () -> driverXbox.getLeftX() * -1)
          .withControllerRotationAxis(driverXbox::getRightX)
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);

  /**
   * Clone's the angular velocity input stream and converts it to a
   * fieldRelative input stream.
   */
  SwerveInputStream driveDirectAngle =
      driveAngularVelocity.copy()
          .withControllerHeadingAxis(
              driverXbox::getRightX, driverXbox::getRightY)
          .headingWhile(true);

  /**
   * Clone's the angular velocity input stream and converts it to a
   * robotRelative input stream.
   */
  SwerveInputStream driveRobotOriented =
      driveAngularVelocity.copy().robotRelative(true).allianceRelativeControl(
          false);

  SwerveInputStream driveAngularVelocityKeyboard =
      SwerveInputStream
          .of(m_drivebase.getSwerveDrive(),
              () -> - driverXbox.getLeftY(), () -> - driverXbox.getLeftX())
          .withControllerRotationAxis(() -> driverXbox.getRawAxis(2))
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);
  // Derive the heading axis with math!
  SwerveInputStream driveDirectAngleKeyboard =
      driveAngularVelocityKeyboard.copy()
          .withControllerHeadingAxis(
              ()
                  -> Math.sin(driverXbox.getRawAxis(2) * Math.PI)
                  * (Math.PI * 2),
              ()
                  -> Math.cos(driverXbox.getRawAxis(2) * Math.PI)
                  * (Math.PI * 2))
          .headingWhile(true)
          .translationHeadingOffset(true)
          .translationHeadingOffset(Rotation2d.fromDegrees(0));

  public RobotContainer() {
    configureBindings();

    DriverStation.silenceJoystickConnectionWarning(true);

    // Set the default auto (do nothing)
    autoChooser.setDefaultOption("Do Nothing",
        Commands.runOnce(m_drivebase::zeroGyroWithAlliance)
            .andThen(Commands.none()));

    // Add a simple auto option to have the robot drive forward for 1 second
    // then stop
    autoChooser.addOption("Drive Forward (1s)",
        Commands.runOnce(m_drivebase::zeroGyroWithAlliance)
            .withTimeout(.2)
            .andThen(m_drivebase.driveForward().withTimeout(1)));
    autoChooser.addOption("Drive Forward (4s)",
        Commands.runOnce(m_drivebase::zeroGyroWithAlliance)
            .withTimeout(.2)
            .andThen(m_drivebase.driveForward().withTimeout(4)));
    // Put the autoChooser on the SmartDashboard
    SmartDashboard.putData("Auto Chooser", autoChooser);

    if (autoChooser.getSelected() == null) {
      RobotModeTriggers.autonomous().onTrue(
          Commands.runOnce(m_drivebase::zeroGyroWithAlliance));
    }
  }

  private void configureBindings() {
    Command driveFieldOrientedAnglularVelocity =
        m_drivebase.driveFieldOriented(driveAngularVelocity);
    Command driveFieldOrientedDirectAngleKeyboard =
        m_drivebase.driveFieldOriented(driveDirectAngleKeyboard);
    // Command driveFieldOrientedDirectAngle =
    // m_drivebase.driveFieldOriented(driveDirectAngle);
    // Command driveRobotOrientedAngularVelocity =
    // m_drivebase.driveFieldOriented(driveRobotOriented);
    // Command driveFieldOrientedAnglularVelocityKeyboard =
    // m_drivebase.driveFieldOriented(driveAngularVelocityKeyboard);

    if (RobotBase.isSimulation()) {
      m_drivebase.setDefaultCommand(driveFieldOrientedDirectAngleKeyboard);
    } else {
      m_drivebase.setDefaultCommand(driveFieldOrientedAnglularVelocity);
    }

    if (Robot.isSimulation()) {
      Pose2d target =
          new Pose2d(new Translation2d(1, 4), Rotation2d.fromDegrees(90));
      // drivebase.getSwerveDrive().field.getObject("targetPose").setPose(target);
      driveDirectAngleKeyboard.driveToPose(()
                                               -> target,
          new ProfiledPIDController(5, 0, 0, new Constraints(5, 2)),
          new ProfiledPIDController(5, 0, 0,
              new Constraints(
                  Units.degreesToRadians(360), Units.degreesToRadians(180))));
      driverXbox.start().onTrue(Commands.runOnce(
          () -> m_drivebase.resetOdometry(new Pose2d(3, 3, new Rotation2d()))));
      driverXbox.button(1).whileTrue(m_drivebase.sysIdDriveMotorCommand());
      driverXbox.button(2).whileTrue(Commands.runEnd(
          ()
              -> driveDirectAngleKeyboard.driveToPoseEnabled(true),
          () -> driveDirectAngleKeyboard.driveToPoseEnabled(false)));
    }
    if (RobotState.isUtility()) {
      m_drivebase.setDefaultCommand(
          driveFieldOrientedAnglularVelocity); // Override's drive command
                                               // above!

      driverXbox.x().whileTrue(
          Commands.runOnce(m_drivebase::lock, m_drivebase).repeatedly());
      driverXbox.start().onTrue((Commands.runOnce(m_drivebase::zeroGyro)));
      driverXbox.back().whileTrue(m_drivebase.centerModulesCommand());
      driverXbox.leftBumper().onTrue(Commands.none());
      driverXbox.rightBumper().onTrue(Commands.none());
    } else {
      driverXbox.a().onTrue((Commands.runOnce(m_drivebase::zeroGyro)));
      driverXbox.start().whileTrue(Commands.none());
      driverXbox.back().whileTrue(Commands.none());
      driverXbox.leftBumper().whileTrue(
          Commands.runOnce(m_drivebase::lock, m_drivebase).repeatedly());
      driverXbox.rightBumper().onTrue(Commands.none());
    }
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  public void setMotorBrake(boolean brake) {
    m_drivebase.setMotorBrake(brake);
  }
}
