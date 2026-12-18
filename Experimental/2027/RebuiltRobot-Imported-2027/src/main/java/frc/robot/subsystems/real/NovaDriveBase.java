// Copyright (c) 2026, Quasics Robotics and other contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.real;

import static org.wpilib.units.Units.Meters;

//TODO: Thrifty changed everything(?) so we need to update everything(?) thrifty -->
// Thrifty API : https://software.thethriftybot.com/javadoc/latest/index.html
//https://docs.thethriftybot.com/software/thriftylib/latest/overview

import com.ctre.phoenix6.hardware.Pigeon2;
import com.thrifty.nova.Nova;
import com.thrifty.nova.NovaConfig;
import com.thrifty.core.Motor.EncoderType;
import com.thrifty.core.Motor.MotorType;
import com.thrifty.core.MotorControl;
import com.thrifty.canEncoder.CanEncoder;
import com.thrifty.canEncoder.CanEncoderConfig;
import com.thrifty.core.Motor;
import org.wpilib.units.measure.Distance;
import frc.robot.Constants;
import frc.robot.Constants.CanBusIds.ThriftyNovaIds;
import frc.robot.hardware.actuators.NovaMotorControllerPlus;
import frc.robot.hardware.sensors.IGyro;
import frc.robot.hardware.sensors.Pigeon2Wrapper;
import frc.robot.hardware.sensors.ThriftyEncoderWrapper;
import frc.robot.hardware.sensors.TrivialEncoder;

public class NovaDriveBase extends AbstractDrivebase {
  /** Track width (distance between left and right wheels) in meters. */
  public static final Distance TRACK_WIDTH = Meters.of(0.546); /* 21.5 inches (updated to 2026) */

  private final TrivialEncoder m_leftEncoder;
  private final TrivialEncoder m_rightEncoder;

  private final IGyro m_gryo;

  @Override
  protected final IGyro getGyro() {
    return m_gryo;
  }

  @Override
  protected final TrivialEncoder getLeftEncoder() {
    return m_leftEncoder;
  }

  @Override
  protected final TrivialEncoder getRightEncoder() {
    return m_rightEncoder;
  }

  /**
   * Creates a new NovaDriveBase, using the default motor controller IDs
   * specified in Constants.CanBusIds. (This is the constructor that should be
   * used in most... if not all... cases, since it will ensure that the correct
   * motor controller IDs are used, and that the followers are correctly
   * configured to follow the leaders, etc. If you need to use different motor
   * controller IDs for some reason, then you can use the other constructor, but
   * be sure to use it correctly.)
   *
   * @see #NovaDriveBase(ThriftyNova, ThriftyNova)
   */
  
  /*Please note that the Nova configuration calls for the Nova "bus" ID, "can" id, and a motor type. These values are currently placeholders
   and (when we actually have a robot to test) need to be changed. */
  public NovaDriveBase() {
    this(new Nova(0, ThriftyNovaIds.LEFT_LEADER_ID, MotorType.NEO),
        new Nova(0, ThriftyNovaIds.RIGHT_LEADER_ID, MotorType.NEO));
  }

  /**
   * Creates a new NovaDriveBase.
   *
   * Note that the motor controllers passed in here should be the "leader" motor
   * controllers (i.e., the ones that the followers will be configured to
   * follow). If you pass in the "follower" motor controllers here, then the
   * followers won't be correctly configured to follow the leaders, and the
   * drivebase won't work correctly. (And if you pass in a mix of leaders and
   * followers, then the behavior will be... well, it will be weird, and
   * probably not what you want.)
   *
   * @param leftController  the ThriftyNova motor controller for the left side
   * @param rightController the ThriftyNova motor controller for the right side
   */
  public NovaDriveBase(
      Nova leftController, Nova rightController) {
    super(
        new NovaMotorControllerPlus(leftController),
        new NovaMotorControllerPlus(rightController),
        TRACK_WIDTH);

    // Configure followers to follow the leaders.
    configureMotorControllersForFollowing(
        ThriftyNovaIds.LEFT_LEADER_ID, ThriftyNovaIds.LEFT_FOLLOWER_ID);
    configureMotorControllersForFollowing(
        ThriftyNovaIds.RIGHT_LEADER_ID, ThriftyNovaIds.RIGHT_FOLLOWER_ID);

    //
    // Configure the leading motors.
    //

    // Configure the encoder type. (Note that only the leaders need to know this,
    // since we won't read encoder data from the followers.)
    NovaConfig configLeft = new NovaConfig();
    configLeft.encoderType = EncoderType.INTERNAL;
    configLeft.inverted = false;

    NovaConfig configRight = new NovaConfig();
    configRight.encoderType = EncoderType.INTERNAL;
    configRight.inverted = true;

    // TODO: Configure the leaders so that they are *not* a follower of anything.
    //
    // FINDME(Robert): This is important to do to ensure that the leader motor
    // controllers are correctly configured even if they get swapped out. It can be
    // done with ~1 line of code per motor.

    // Apply the configuration settings to the motors.
    leftController.applyConfig(configLeft);
    rightController.applyConfig(configRight);

    // Ensure that we actually get voltage, vel, and position at 20 ms freq
    // https://docs.thethriftybot.com/thrifty-nova/software-resources/configure-can-frequency
    rightController.canFreq
        .setFault(.25) // transmit faults every .25s (250ms) (4hz)
        .setSensor(.01) // transmit encoder feedback every .01s (10ms) (100hz)
        .setQuadSensor(.01) // same for external encoder feedback
        .setControl(.02) // transmit control frames every .02s (20ms) (50hz)
        .setCurrent(.20); // transmit current feedback every .2s (200ms) (5hz)

    leftController.canFreq
        .setFault(.25) // transmit faults every .25s (250ms) (4hz)
        .setSensor(.01) // transmit encoder feedback every .01s (10ms) (100hz)
        .setQuadSensor(.01) // same for external encoder feedback
        .setControl(.02) // transmit control frames every .02s (20ms) (50hz)
        .setCurrent(.20); // transmit current feedback every .2s (200ms) (5hz)

    //
    // Set up the TrivialEncoders we'll use to handle accessing the data from the
    // motors.
    //
    final Distance wheelDiam = Constants.WHEEL_RADIUS.times(2);
    m_leftEncoder = new ThriftyEncoderWrapper(leftController, wheelDiam, Constants.DRIVEBASE_GEAR_RATIO);
    m_rightEncoder = new ThriftyEncoderWrapper(rightController, wheelDiam, Constants.DRIVEBASE_GEAR_RATIO);

    //
    // Set up the gyro.
    //
    Pigeon2 pigeon = new Pigeon2(0, 0, Constants.CanBusIds.PIGEON2_CAN_ID);
    m_gryo = new Pigeon2Wrapper(pigeon);
  }

  /**
   * Configures a follower ThriftyNova motor controller to follow a leader
   * ThriftyNova
   * motor controller.
   *
   * Note that this is important to do in code (instead of just setting the
   * followers to follow the leaders simply be using a configration app) to
   * ensure that the followers will be correctly configured even if a motor
   * controller gets swapped out (e.g., if a controller gets damaged and needs
   * to be replaced, or if we need to swap a controller from one side of the
   * drivebase to the other for some reason, etc.).
   *
   * @param leaderId   CAN ID of the leader ThriftyNova motor controller
   * @param followerId CAN ID of the ThriftyNova motor controller that should be
   *                   configured to follow the leader
   */
  private void configureMotorControllersForFollowing(
      int leaderId, int followerId) {
    try (Nova follower = new Nova(0, followerId, MotorType.NEO)) {
      // Configure the motor to follow the leader
      //
      // Pass second parameter of 'true' to invert the direction (i.e., to run in the
      // opposite direction as the leader): this isn't wanted for the drive base.
      follower.follow(0, leaderId, MotorType.NEO);
    } catch (Exception e) {
      // Something went wrong when releasing the follower: log the error.
      e.printStackTrace();
    }
  }

  // We've removed @Override periodic, but be sure to use super.periodic if we
  // ever need to resurrect it.
}
