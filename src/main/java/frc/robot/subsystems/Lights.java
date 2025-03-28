// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;


import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


/* * * * * * * * * 
 * From Chat-GPT
 *  🔌 Wiring the am-2916 LED Strip
 *
 * 
 * 1. Understanding the Wiring
 * The Red-White-Black wires typically correspond to:​
 *    Red: +5V Power​
 *  White: Data Signal​
 *  Black: Ground (GND)​
 * 2. Power Considerations
 * 
 * Each WS2812B LED can draw up to 60 milliamps at full brightness (white). For 300 LEDs, this totals approximately 18 amps. The Voltage Regulator Module (VRM) on an FRC robot provides a maximum of 2 amps at 5V, which is insufficient for the entire strip.​
 * Chief Delphi
 * Options:
 * Use a Shorter Segment: Limit the strip to about 2 feet (approximately 36 LEDs) to stay within the VRM's 2A limit.​
 * External 5V Power Supply: For longer strips, use a dedicated 5V power source capable of supplying the necessary current. Ensure all components share a common ground.​
 * 3. Connecting to the RoboRIO
 * Data Signal (White Wire): Connect to a PWM port on the RoboRIO (e.g., PWM 0).​
 * Ground (Black Wire): Connect to the common ground shared with the RoboRIO and power supply.​
 * * * * * * */

public class Lights extends SubsystemBase {

  private final AddressableLED led;
  private final AddressableLEDBuffer ledBuffer;
  
  public Lights() {
    led = new AddressableLED(0);
    ledBuffer = new AddressableLEDBuffer(36); // Number of LED's in use
    led.setLength(ledBuffer.getLength());
    led.start();

  }

  private void setLEDColors(int r, int g, int b) {
    for (int i = 0; i < ledBuffer.getLength(); i++) {
      ledBuffer.setRGB(i, r, g, b);
    }
    led.setData(ledBuffer);
  }

  @Override
  public void periodic() {

  }  
}
