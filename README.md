# Two Axis Pen Plotter

![Main Photo](media/photos/11-overall-plotter.jpg)

Converting an HP Deskjet 1110 printer into a pen plotter

## Overview
This project repurposes the motors, optical encoders and mechanical assembly of an old inkjet printer using an ESP32. The plotter is capable of repeatable point to point positioning and follow trajectories defined as waypoints.

## Motivation
This was built as a fun summer project to learn more about control systems with hardware that I already had on hand.

## System Architecture
![System Architecture](media/photos/pen-plotter-architecture.drawio.svg)

The power for the entire circuit comes from the printer's original 22V power supply which is used to power the DC motors for the X and Y axis. The onboard PCB steps the 22V down to 3.3V which is used to power all other peripherals. 

The printer already had quadrature optical encoders for both the X and Y axes. These along with the limit switch for the X axis and the paper feed sensor on the Y axis allows the ESP32 to determine the position of the carriage on the paper. The firmware on the ESP32 takes this position and the programmed waypoints in order to command the motors through the L298N motor driver and a servo controls whether the pen draws or not. 

## Hardware

### Printer Teardown

- Disassembled and cleaned the entire printer
- Attempted to reuse the original microcontroller, but it was proprietary so decided to use an ESP32
- Tapped the original 22 V power supply and 3.3 V from the PCB
- Disassembled the mechanical assembly and removed the gears preventing the Y axis (paper feed axis) from going backwards

<table>
  <tr>
    <td align="center">
      <img src="media/photos/02-printer-teardown.jpg" width="350">
      <br>
      <b>Printer Teardown</b>
    </td>
    <td align="center">
      <img src="media/photos/03-original-controller-board.jpg" width="350">
      <br>
      <b>Original Controller Board</b>
    </td>
  </tr>
</table>

### Reverse Engineering and Sensors

- Tried every safe permutation of pinouts on the quadrature encoders using the 3.3 V power supply, multimeter and oscilloscope
- Connected the quadrature outputs to a Schmitt trigger inverter to clean the signals
- Added a limit switch on the X axis for homing
- Made an IR paper feed sensor using an IR emitter-detector pair and a Schmitt trigger inverter for Y axis homing

<table>
  <tr>
    <td align="center">
      <img src="media/photos/05-carriage-sensor-board.jpg" width="350">
      <br>
      <b>Carriage Sensor Board</b>
    </td>
    <td align="center">
      <img src="media/photos/06-optical-sensor-closeup.jpg" width="350">
      <br>
      <b>Optical Sensor Closeup</b>
    </td>
  </tr>
</table>

### Electronics and Assembly

- Identified and connected the DC motor wires for the two axes to an L298N dual-channel H-bridge motor controller
- Disassembled the carriage and hot-glued a servo and pen for drawing
- Connected all subsystems to an ESP32 dev board soldered on a perfboard

<table>
  <tr>
    <td align="center">
      <img src="media/photos/09-motor-driver-wiring.jpg" width="350">
      <br>
      <b>Motor Driver Wiring</b>
    </td>
    <td align="center">
      <img src="media/photos/10-esp32-wiring.jpg" width="350">
      <br>
      <b>ESP32 Wiring</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="media/photos/07-pen-mount.jpg" width="350">
      <br>
      <b>Servo and Pen Mount</b>
    </td>
    <td align="center">
      <img src="media/photos/08-assembled-prototype.jpg" width="350">
      <br>
      <b>Assembled Prototype</b>
    </td>
  </tr>
</table>


## Firmware
### Position and Velocity estimation
- Interrupts are triggered by a rising edge on the first channel of the quadrature encoders, checks the state of the other channel to determine the direction and updates a counter for the X or Y axis
- Direct GPIO register access reduces the time spent in the ISR
- X axis moves the carriage until it hits a limit switch which generates an interrupt to reset the count for X axis to 0
- Y axis moves the paper until it trips the IR paper feed sensor, generating an interrupt to set the Y counter to a known offset
- Velocity estimation calculates the raw velocity by dividing the counts moved by time elapsed
- An exponential moving average uses the raw velocity to update the final velocity estimate

### Motor Characterization
- The relationship between PWM duty cycle and motor velocity was found to be non-linear
- Automated script in firmware/characterization/datacollection.txt applied different PWM values for both axes and measured the resulting average, minimum, maximum and standard deviation for velocities
<table>
  <tr>
    <td align="center">
      <img src="media/photos/xpwm-vel.png" width="400">
      <br>
      <b>X-axis Motor Characterization</b>
    </td>
    <td align="center">
      <img src="media/photos/ypwm-vel.png" width="400">
      <br>
      <b>Y-axis Motor Characterization</b>
    </td>
  </tr>
</table>

- Average velocities were used to create a lookup table for the velocity PID controller
- Linear interpolation was used to estimate PWM values between characterized operating points

### Cascaded Control System
- A single position PID controller did not work reliably, needing excessive correction through the integral term to get the motor unstuck
- Instead a position controller sets the desired velocity which is then realized by a cascaded velocity controller that sets the motor PWM
- Estimates from the lookup table act as a baseline for the velocity controller, so the controller only makes minor adjustments
- Velocity error integral is limited to prevent the PWM values from jumping after the motor is stuck

### Trajectory
- Trajectory is defined as an array of 'Point' struct, which defines a point in 2D space
- A constant drawing velocity is used to calculate the duration of each line segment
- Linear interpolation in time smoothly slides the target for the position controller to follow
- If either of the axes falls too far behind the target, the interpolation is paused until that axis has caught up

## Testing and Results

### Controller Tuning
This was done through trial and error, changing the different gains and measuring the average absolute error while drawing the test hexagon
<table>
  <tr>
    <td align="center">
      <img src="media/photos/13-repeated-hexagon-tests.jpg" width="350">
      <br>
      <b>Repeated Hexagon Tests</b>
    </td>
    <td align="center">
      <img src="media/photos/14-hexagon-test.jpg" width="350">
      <br>
      <b>Hexagon Test</b>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="media/photos/15-alternate-hexagon-test.jpg" width="350">
      <br>
      <b>Alternate Hexagon Test</b>
    </td>
    <td align="center">
      <img src="media/photos/16-trajectory-imperfections.jpg" width="350">
      <br>
      <b>Trajectory Imperfections</b>
    </td>
  </tr>
</table>

### Performance
The lowest average absolute error I found was 23.6 counts, which translates to ~3mm (Based on the spatial resolution of the X axis) of real life distance. However when both axes moved together, the result was often wobbly

### Demonstration
[Watch the plotter in action](media/videos/plotter-drawing-demo.mp4)

## Challenges and Limitations
- The biggest problem was the linear guide rods of the old printer had rusted, causing the carriage to often get stuck
- The two axes often loose synchronization during diagonal movements
- Increasing the drawing velocity causes the pen to overshoot the waypoints

## Future Improvements
- Replacing the linear guide rod could improve accuracy
- Acceleration and declaration profiles could help with overshoot

## Repository Structure

```text
PenPlotter/
├── README.md
├── data/
│   └── plotterdata.xlsx
├── firmware/
│   ├── characterization/
│   │   └── datacollection.txt
│   ├── experiments/
│   └── plotter/
│       ├── platformio.ini
│       └── src/
│           ├── main.cpp
│           └── pins.h
└── media/
    ├── photos/
    └── videos/
```


## Getting Started

- Install VS Code and the PlatformIO extension.
- Open `firmware/plotter` as a PlatformIO project.
- Build the firmware using PlatformIO.
- Refer to `src/pins.h` for GPIO assignments and `src/main.cpp` for controller gains, waypoints and drawing velocity.

The firmware is specific to the modified printer and may require changes to pin assignments, homing offsets and controller gains for other hardware.

## References

- [PlatformIO Documentation](https://docs.platformio.org/)
- [Arduino ESP32 Documentation](https://docs.espressif.com/projects/arduino-esp32/en/latest/)
- [ESP32Servo Library](https://github.com/madhephaestus/ESP32Servo)

## License

This project is licensed under the MIT License. See [LICENSE](LICENSE) for details.
