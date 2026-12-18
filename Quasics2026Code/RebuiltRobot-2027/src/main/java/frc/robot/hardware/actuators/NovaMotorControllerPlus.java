// Copyright (c) 2026, Matthew J. Healy and other Quasics contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.hardware.actuators;

import static org.wpilib.units.Units.Volts;

//import com.thethriftybot.devices.ThriftyNova;

import java.io.Closeable;
import java.io.IOException;

import com.thrifty.nova.Nova;

/** IMotorControllerPlus specialization for Thrifty Nova motors. */
public class NovaMotorControllerPlus
    extends IMotorControllerPlus.MotorControllerPlus {
  /**
   * Constructor.
   *
   * @param controller the motor controller being wrapped
   */
  public NovaMotorControllerPlus(Nova controller) {
    super(controller,
        // Voltage retrieval
        () -> Volts.of(controller.getVoltage()),
        // Closer
        new Closeable() {
          public void close() throws IOException {
            try {
              controller.close();
            } catch (Exception e) {
              throw new IOException(e);
            }
          }
        },
        // Is brake mode supported?
        true,
        // "Set brake mode (on/off)"
        (Boolean b) -> {
          controller.setBrakeMode(b);
        });
  }
}
