// Copyright (c) 2025-2026, Matthew J. Healy and other Quasics contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.real;

import org.wpilib.hardware.led.AddressableLEDBufferView;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.command2.SubsystemBase;
import frc.robot.subsystems.interfaces.ILighting;
import java.io.IOException;

/**
 * Implements a subsystem that is wrapped around an AddressableLEDBufferView,
 * allowing for independent control of different segments of a lighting strip.
 */
public class LightingBuffer extends SubsystemBase implements ILighting {
  /** The buffer view being manipulated by this subsystem. */
  private final AddressableLEDBufferView m_buffer;

  /** Optional function used to supply color values while robot is disabled. */
  private ColorSupplier m_disabledColorSupplier = null;

  /**
   * If true, the logical direction for indices of the buffer (true == 0 ->
   * size-1; false == size-1 to 0).
   */
  private boolean m_forward = true;

  /**
   * Creates a new LightingBuffer.
   *
   * @param view the buffer view to be manipulated by this subsystem
   */
  public LightingBuffer(AddressableLEDBufferView view) {
    this(view, true);
  }

  /**
   * Creates a new LightingBuffer.
   *
   * @param view    the buffer view to be manipulated by this subsystem
   * @param forward establishes logical direction for indices in the buffer
   * 
   * @see #setForward(boolean)
   */
  public LightingBuffer(AddressableLEDBufferView view, boolean forward) {
    m_buffer = view;
    m_forward = forward;
  }

  /**
   * Sets the logical direction for indices of the buffer:
   * <ul>
   * <li>true indicates that index 0 is the first light in the sequence when
   * updating LEDs
   * <li>false indicates that index 0 is the last light in the sequence when
   * updating LEDs
   * </ul>
   *
   * @see
   *      #setStripColor(frc.robot.subsystems.interfaces.ILighting.ColorSupplier)
   */
  public void setForward(boolean forward) {
    m_forward = forward;
  }

  @Override
  public int getLength() {
    return m_buffer.getLength();
  }

  @Override
  public void setStripColor(ColorSupplier function) {
    final int maxIndex = getLength() - 1;
    for (var i = 0; i < m_buffer.getLength(); i++) {
      int pos = (m_forward ? i : (maxIndex - i));
      m_buffer.setLED(pos, function.getColorForLed(i));
    }
  }

  @Override
  public void setDisabledSupplier(ColorSupplier function) {
    m_disabledColorSupplier = function;
  }

  @Override
  public void periodic() {
    if (m_disabledColorSupplier != null && RobotState.isDisabled()) {
      setStripColor(m_disabledColorSupplier);
    }
  }

  @Override
  public void close() throws IOException {
    // No-op: we have no resources to be closed.
  }
}
