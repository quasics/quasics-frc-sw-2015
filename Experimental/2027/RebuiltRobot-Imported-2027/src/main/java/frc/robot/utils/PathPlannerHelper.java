// Copyright (c) 2026, Quasics Robotics and other contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils;
//TODO: Get a new dashboard...
// This seems like its all on the (discontinued) dashboard
import static org.wpilib.units.Units.Degrees;
 import com.pathplanner.lib.auto.AutoBuilder;
 import com.pathplanner.lib.controllers.PPLTVController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
// import org.wpilib.smartdashboard.SendableChooser;
// import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.subsystems.interfaces.IDrivebase;

// /** Add your docs here. */
// public class PathPlannerHelper {
//   private SendableChooser<Command> m_chooser;

//   public PathPlannerHelper(IDrivebase drivebase) {
//     com.pathplanner.lib.config.RobotConfig config = null;
//     try {
//       config = com.pathplanner.lib.config.RobotConfig.fromGUISettings();
//       System.out.println("Auto Config settings");
//       System.out.println("Holonomic:" + config.isHolonomic);
//       System.out.println("Mass (Kg):" + config.massKG);
//       System.out.println("Moment of Inertia:" + config.MOI);
//       System.out.println(
//           "Wheel Radius:" + config.moduleConfig.wheelRadiusMeters);
//       System.out.println("Gearing:" + config.moduleConfig.driveMotor);
//       System.out.println(
//           "Max Speed:" + config.moduleConfig.maxDriveVelocityMPS);
//       System.out.println("Wheel COF:" + config.moduleConfig.wheelCOF);
//       System.out.println("Drive Motor:" + config.moduleConfig.driveMotor);
//       System.out.println(
//           "Drive Current Limit:" + config.moduleConfig.driveCurrentLimit);

//     } catch (Exception e) {
//       e.printStackTrace();
//     }

//     AutoBuilder.configure(drivebase::getOdometryPose, drivebase::resetOdometry,
//         drivebase::getSpeed,
//         (speeds, feedforwards) -> drivebase.driveWithPid(speeds),
//         new PPLTVController(0.02), config, () -> {
//           System.out.println("Autos: " + AutoBuilder.getAllAutoNames());
//           System.out.println(
//               "Is AutoBuilder Configured: " + AutoBuilder.isConfigured());
//           var alliance = MatchState.getAlliance();
//           if (alliance.isPresent()) {
//             return alliance.get() == Alliance.RED;
//           }
//           return false;
//         }, drivebase.asSubsystem());
//     m_chooser = AutoBuilder.buildAutoChooser();
//     m_chooser.setDefaultOption("doNothingAtHub", doNothingAtHub(drivebase));

//     SmartDashboard.putData("Auto Chooser", m_chooser);
//   }

//   /**
//    * Get the auto command which is selected in our dropdown
//    *
//    * @return the auto command by the queried name
//    */
//   public Command getAuto() {
//     System.out.println("Auto chooser" + m_chooser.getSelected());
//     return m_chooser.getSelected();
//   }

//   public String getAutoName() {
//     return m_chooser.getSelected().getName();
//   }

//   // TODO: Must consider red/blue alliance positioning.
//   public Command doNothingAtHub(IDrivebase drivebase) {
//     drivebase.resetOdometry(
//         // new Pose2d(new Translation2d(3.879, 3.942), new Rotation2d(0)));
//         new Pose2d(new Translation2d(13, 4), new Rotation2d(Degrees.of(180))));
//     return Commands.print("Just sit there");
//   }
// }
