// Copyright (c) 2026, Matthew J. Healy and other Quasics contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.hardware.sensors;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import com.thrifty.nova.Nova;
import com.thrifty.nova.NovaConfig;
import com.thrifty.core.Motor.MotorType;
import com.thrifty.core.MotorControl;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import java.io.IOException;

/**
 * Convenience wrapper, allowing a ThriftyNova to be read in the same (general)
 * way as a normal WPLib Encoder.
 */
public class ThriftyEncoderWrapper implements TrivialEncoder {
  private static final boolean DEBUG = false;

  /** Wrapped Thrifty Nova controller, providing access to encoder data. */
  final Nova m_motorController;

  /**
   * Outer diameter of the wheel. (Used to convert "revolutions" to linear
   * distance.)
   */
  final Distance m_wheelCircumference;

  /**
   * Gear ratio for the drive base (e.g., "8.45" if it will take 8.45
   * revolutions of the motor to make the actual wheels turn 1 time).
   */
  final double m_gearing;

  final double m_distanceScalingFactorForGearing;

  /**
   * Constructor. (This assumes that the motor is directly connected to the
   * wheel, or effectively having 1:1 gearing).
   *
   * @param motorController    ThriftyNova object being wrapped for "normal" use
   * @param wheelOuterDiameter outer diameter of the wheel being turned by the
   *                           motor
   */
  public ThriftyEncoderWrapper(
      Nova motorController, Distance wheelOuterDiameter) {
    this(motorController, wheelOuterDiameter, 1.0);
  }

  /**
   * Constructor.
   *
   * @param motorController    ThriftyNova object being wrapped for "normal" use
   * @param wheelOuterDiameter outer diameter of the wheel being turned by the
   *                           motor
   * @param gearing            gearing ratio from the motor to the wheel (e.g.,
   *                           8.45)
   */
  public ThriftyEncoderWrapper(Nova motorController,
      Distance wheelOuterDiameter, double gearing) {
    m_motorController = motorController;
    m_wheelCircumference = wheelOuterDiameter.times(Math.PI);
    m_gearing = gearing;

    final Distance wheelCircumference = wheelOuterDiameter.times(Math.PI);
    // scaling factor to convert from "revolutions" to "meters traveled by the
    // wheel", accounting for gearing (e.g., if gearing is 8.45, then the wheel will
    // only turn 1/8.45 of a revolution for every revolution of the motor)
    m_distanceScalingFactorForGearing = wheelCircumference.div(gearing).in(Meters);
    if (DEBUG) {
      System.out.println("Wheel circumference: " + wheelCircumference);
      System.out.println("Using gear ratio: " + gearing);
      System.out.println("Adjustment for gearing (m/rotation): "
          + m_distanceScalingFactorForGearing);
    }
  }

  @Override
  public Distance getPosition() {
    final double currentRevolutions = m_motorController.getPosition();
    return Meters.of(currentRevolutions * m_distanceScalingFactorForGearing);
  }

  @Override
  public LinearVelocity getVelocity() {
    final double currentRotationsPerSecond = m_motorController.getVelocity();
    // (revs/sec) * circumferenceTraveled/rev / gearingRatio) --> (meters/sec)
    final double metersPerRotation = m_wheelCircumference.in(Meters);
    return MetersPerSecond.of(
        currentRotationsPerSecond * metersPerRotation / m_gearing);
  }

  @Override
  public void reset() {
    m_motorController.setIntPosition(0); //There're like 3 different types of sensors to detect 
  //position, 'nd I do not know wht they(/the differences between them) mean/are/chnge. Please observe
  //the docs if issues arise: https://docs.thethriftybot.com/software/thriftylib/latest/encoders
  }

  @Override
  public void close() throws IOException {
    // No-op: ThriftyNova should be closed through the MotorController
    // interface.
  }

  @Override
  public double getRawPosition() {
    return m_motorController.getAbsPosition();
  }
}
