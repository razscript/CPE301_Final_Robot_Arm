# CPE301: Robot Arm Project

## Project scope

This Arduino Mega 2560 project controls a four-servo robot arm with two analog
joysticks, a DF2301Q voice sensor, a 16×2 parallel LCD, and an Adafruit
PCA9685 servo driver. The driver communicates over I2C at its default address
(`0x40`) and sends PWM signals at 50 Hz. The four controlled joints are base
pan, arm lift, arm reach, and claw grip.

On startup, the sketch initializes the driver and commands all four joints to
their configured home angles. The blue LED indicates the initial OFF/waiting
state. Pressing the dedicated start button (D2) acts as an on/off toggle: the
first press turns the blue LED off and the green LED on and enables the
joysticks. Pressing D2 again stops joystick updates and leaves the servos at
their last commanded positions in the blue wait state. D2 processing can be
delayed during a voice gesture; see the voice section below.

## Video Presentation
([Watch presentation on YouTube](https://www.youtube.com/watch?v=h-RftS-GDvY))

## Control flow

```mermaid
flowchart TD
    A[Power on / reset] --> B[Initialize inputs, LEDs, voice sensor, PCA9685]
    B -->|Success| C[Home all joints; blue LED on]
    B -->|PCA9685 communication failure| X[Red LED on: fatal state]
    C --> R[LCD: System Ready]
    R --> D[WAIT state: blue LED on, joystick axes ignored]
    D -->|D2 falling-edge interrupt| E[ISR debounces and sets startRequested]
    E --> H[ACTIVE state: blue off, green on, joysticks enabled]
    H --> V[Poll voice sensor; apply joint commands]
    V -->|Servo write failure| X
    H --> I[At most every 20 ms read joystick axes]
    I --> J[Apply deadzone and proportional angle change]
    J --> K[Clamp angles to joint limits]
    K --> L[Write servo positions through PCA9685]
    L --> Q{PCA9685 write successful?}
    Q -->|No| X
    Q -->|Yes| M{Angle request outside limits?}
    M -->|Yes| N[Flash yellow; continue motion]
    M -->|No| I
    N --> I
    H -->|D2 pressed again| D
    X -->|D2 retry, home all joints| D
    D -. D6 button .-> O[Home lift and reach]
    D -. D7 button .-> P[Home pan and claw]
```

The start button uses a small ISR to latch a debounced (220 ms) falling-edge
event; the main loop also polls the pin as a backup and toggles between WAIT
(blue) and ACTIVE (green). With `INPUT_PULLUP`, wire the normally-open button
from D2 to GND so pressing it creates the falling edge.
The Mega 2560 supports external interrupts on pins 2, 3, 18, 19, 20, and 21.
This sketch uses pin 2 for the separate start/reset button. A fatal PCA9685
initialization or servo-output communication failure turns on red; pressing D2 retries driver
initialization and homes the arm. On success, the controller returns to blue
OFF/waiting state. Angle-limit violations are warnings, not fatal errors: the
requested angle is clamped, yellow flashes, and control continues.
Some Serial messages still say `D18`; the configured start button pin is D2.
The fatal checks cover PCA9685 initialization and I2C output writes; the project
does not have sensors to detect a physically jammed or damaged servo.

## Joystick controls

Each joystick axis controls one joint. Deflecting an axis changes its target
angle; returning the stick to center stops movement. The direction of physical
movement for increasing angle depends on servo mounting and joystick wiring.

| Controller | Axis / input | Joint action |
| --- | --- | --- |
| Joystick 1 | X (A0), left/right | Arm reach: move forward/back |
| Joystick 1 | Y (A1), up/down | Arm lift: move up/down |
| Joystick 1 | Button (D6) | Home lift and reach |
| Joystick 2 | X (A2), left/right | Base pan: rotate left/right |
| Joystick 2 | Y (A3), up/down | Claw grip: open/close |
| Joystick 2 | Button (D7) | Home pan and claw |
| Start/reset button | D2 to GND | Toggle WAIT/ACTIVE; in fatal state, retry and home all joints |

A raw analog value above the center value (512) increases the joint angle; a
value below center decreases it. Reverse the relevant speed in the sketch if
the assembled arm moves opposite to the desired direction. The sketch reads
A0–A3 using the Mega 2560 ADC registers, with AVCC as the reference and
10-bit results (0–1023).

## Joint limits and motion behavior

Angles are clamped in software to the following ranges:

| Joint | PCA9685 channel | Minimum | Maximum | Home |
| --- | ---: | ---: | ---: | ---: |
| Base pan | 0 | 0° | 180° | 90° |
| Arm lift | 1 | 80° | 105° | 90° |
| Arm reach | 2 | 70° | 125° | 90° |
| Claw grip | 3 | 10° | 110° | 60° |

These are software limits; verify they are mechanically safe for the actual
linkages before operation. In ACTIVE mode, joystick updates are limited to
one every 20 ms (at most 50 times per second), apply a 40-count deadzone around
joystick center, and allow a
maximum joystick change of 8° per update. It maps commanded angles from 0–180° to
PCA9685 pulse values 100–500.

The joystick home buttons home their joint pairs in any non-fatal state without
changing the WAIT/ACTIVE state; only D2 toggles it. The Serial Monitor runs at 9600
baud and reports startup, state changes, homing actions, moving joint angles,
angle-limit warnings, and fatal PCA9685 communication errors.

## Status LEDs

Use one current-limiting resistor (typically 220–330 ohms, sized for the LED)
in series with each LED. The sketch drives the LED pins HIGH to turn them on
using the Mega 2560's GPIO registers: D48/D49 use PL1/PL0, and D50/D51 use
PB3/PB2. This register mapping requires an ATmega2560.

| LED | Mega pin | Meaning |
| --- | ---: | --- |
| Blue | 48 | WAIT state (joysticks ignored); also returns after a successful fatal reset |
| Green | 49 | ACTIVE state; joysticks enabled |
| Yellow | 50 | Flashes while a requested joint angle is outside its software limit; control continues |
| Red | 51 | Fatal PCA9685 initialization or servo-output communication failure; D2 retries and homes |

## LCD configuration

The sketch uses the `LiquidCrystal` library with a 16-column, 2-row parallel
LCD in 4-bit mode. The LCD data labels below are LCD pins, not Mega pin numbers.

| LCD signal | Mega pin |
| --- | ---: |
| RS | 13 |
| Enable (E) | 12 |
| D4 | 11 |
| D5 | 10 |
| D6 | 9 |
| D7 | 8 |

After successful startup the first row displays `System Ready`. Pressing D2
to activate or stop the controller displays `System ON` or `System OFF`.
Each servo write updates the second row with the channel and requested angle,
for example `Ch3: 60`:

| Channel | Joint |
| ---: | --- |
| 0 | Pan |
| 1 | Lift |
| 2 | Reach |
| 3 | Claw |

This is the most recently attempted servo output, not a measured position or
confirmation of a successful write. In ACTIVE mode, the sketch writes all four
channels on each update, so the claw value is normally the last one shown,
even when another joint moves. Voice and home commands also update the row;
later writes can overwrite it. Switching states clears the display.

The sketch does not display fatal errors on the LCD; use the red LED and Serial
Monitor. Homing writes occur before the LCD is initialized at startup, so those
readings are not reliable. If PCA9685 initialization fails at startup, LCD
initialization is skipped, including after a successful retry.

## Voice recognition configuration (DFRobot DF2301Q)

Set the sensor to UART mode and connect it to the Mega's hardware `Serial2`.
Cross the transmit and receive lines:

| DF2301Q | Mega pin |
| --- | ---: |
| VCC | 5V |
| GND | GND |
| TX | Pin 17 (RX2) |
| RX | Pin 16 (TX2) |

At startup the sketch initializes Serial2 at 9600 baud and sends commands to
set the sensor volume to 5 and unmute it. The UART library's `begin()` checks
only that a serial port was supplied; it does not confirm that the sensor is
connected or that configuration commands were received. The PCA9685 remains on
I2C pins 20 and 21.

While ACTIVE, the sketch reads buffered UART messages after 20 ms with no
increase in buffered bytes, then prints nonzero command IDs with a timestamp
to the 9600-baud Serial Monitor. This idle period helps the library receive
complete packets; unusually long gaps or buffer overflow can still lose
messages. Incoming bytes are discarded in WAIT or FATAL states. The library
does not distinguish a communication failure from no valid command.

Train the sensor's custom command slots with phrases of your choice. Commands are mapped as the following:

| Command ID | Command Phrase | Robot Arm Does |
| --- | ---: | --- |
| * | Hello Robot or Hello Dummy | Starts Voice Commands |
| 5 | Make Claw Open | Opens the claw |
| 6 | Make Claw Close | Closed the claw |
| 7 | Reach Backwards 30 Degrees | Moves arm backwards |
| 8 | Reach Forward 30 Degrees | Moves arm forward |
| 9 | Lift Up | Lifts arm UP |
| 10 | Lift Down | Lifts arm DOWN |
| 11 | Let's Dance | Predefined command to make arm dance |
| 12 | Wave to everyone | Predefined command to wave arm |
| 13 | Do you agree? | Predefined command to nod yes |
| 27 | Move right 30 Degrees | Pans arm to the right |
| 28 | Move left 30 Degrees | Pans arm to the left |

IDs 27 and 30 are the fixed phrases **"Turn left thirty degrees"** and
**"Turn right thirty degrees"**. Each joint stays within its configured limits;
an out-of-range lift, reach, or pan request flashes yellow and logs a warning.
A failed servo
write enters the fatal state. Lift, reach, and pan voice commands are immediate
steps, not limited to the joystick's 8° per update. The first claw step occurs
after one second; it stops at the limit, on WAIT or FATAL, or when the claw
joystick or D7 home button is used. A new claw command replaces its direction
and restarts the one-second interval. Keep the relevant joysticks centered to
avoid overriding voice motion. Physical movement direction depends on servo
mounting.

Custom IDs 11, 12, and 13 run preset gestures. Their `customDelay()` waits are
blocking: joystick input, home buttons, warning updates, and processing a D2
press pause until the gesture finishes. The programmed waits total about 3, 4,
and 2 seconds respectively, plus processing time. D2 is **not an emergency
stop**. A servo-write failure sets the fatal state, but the current gesture
code can still attempt later steps before returning to the loop. Keep the arm
clear and disconnect servo power if an immediate stop is needed.

Other IDs are logged without arm movement; the sketch does not configure a
custom wake word. See [voice_command_list.md](./voice_command_list.md) for
learning instructions.

## Circuit diagram

![Robot arm circuit wiring diagram](./robot-arm-project-wire-diagram.png)

## Breadboard wiring guide

Disconnect USB and servo power while wiring. Check the Mega, PCA9685, joystick,
servo, and external-supply specifications before connecting power.

1. **Set up logic power and ground.** Connect Mega 5V to a breadboard positive
   rail and Mega GND to the ground rail. If the breadboard rails are split,
   bridge the sections you intend to use. These rails are for the PCA9685 logic,
   joystick modules, voice sensor, and LCD, not for powering the servos.
2. **Connect the PCA9685 logic and I2C.** Connect driver `VCC` to Mega 5V,
   driver `GND` to common ground, `SDA` to Mega pin 20 (`SDA`), and `SCL` to
   Mega pin 21 (`SCL`).
3. **Connect separate servo power.** Connect a suitable regulated external
   supply's positive output to the PCA9685 servo-power `V+` terminal and its
   negative output to the driver's servo-power `GND` terminal. Join this ground
   to Mega ground. Do **not** connect the servo supply's positive output to
   Mega 5V. Do not power servos from the Mega or a solderless breadboard rail.
   Verify that the supply and wiring can handle the servos' combined startup
   and stall currents. An MB102 breadboard supply may not be sufficient for
   multiple servos; check its current and thermal ratings before using it.
4. **Wire joystick 1.** Connect module `VCC` to 5V and `GND` to common ground;
   connect `VRx` to A0, `VRy` to A1, and `SW` to D6.
5. **Wire joystick 2.** Connect module `VCC` to 5V and `GND` to common ground;
   connect `VRx` to A2, `VRy` to A3, and `SW` to D7.
6. **Add the start/reset button.** Connect a normally-open pushbutton between
   Mega pin 2 and GND. The sketch configures the pin with `INPUT_PULLUP`, so
   it reads LOW when pressed. Do not connect this button to 5V.
7. **Add status LEDs.** For each LED, connect its pin through a separate
   220–330 ohm series resistor to the LED anode (long lead); connect the LED
   cathode (short lead/flat side) to common ground. Use blue on pin 48, green
   on 49, yellow on 50, and red on 51. Check LED polarity before powering.
8. **Connect the four servos.** Connect each servo's signal lead to the signal
   output for PCA9685 channels 0 (pan), 1 (lift), 2 (reach), and 3 (claw).
   Connect servo power and ground to the driver's corresponding `V+` and `GND`
   output rows. Identify the signal, power, and ground leads from the servo
   documentation rather than relying only on wire color.
9. **Wire the LCD.** For a standard HD44780-compatible parallel 16×2 LCD,
   connect VSS to GND, VDD to 5V, and R/W to GND. Connect RS, E, and data
   pins D4–D7 to the Mega pins in the LCD table above; leave LCD D0–D3
   unconnected. Connect the outer terminals of a 10 kΩ potentiometer to 5V and
   GND and its wiper to LCD V0 (contrast). Connect the backlight anode (A) to
   5V and cathode (K) to GND, with a series current-limiting resistor if
   required by the module. Check its pinout and backlight specifications to
   select the resistor.
10. **Connect the voice sensor.** Set it to UART mode, connect VCC to 5V and
    GND to common ground, then connect sensor TX to Mega D17 (RX2) and sensor
    RX to Mega D16 (TX2). Confirm the TX/RX labels on your module.
11. **Inspect before powering up.** Check for reversed power, shorts, and loose
   connections; ensure the servo supply voltage matches the servos and driver.
   Secure the arm and keep hands clear because setup immediately commands home
   positions. Apply servo power and connect the Mega by USB, then open the
   Serial Monitor at 9600 baud.
12. **Start the controller.** The blue LED is on while waiting. Press D2;
    blue turns off, green turns on, and joysticks become active. Press D2
    again to stop and return to blue. D6 and D7 home their joint pairs without
    changing the state. Yellow flashes for angle-limit warnings without stopping
    control. If red turns on, press D2 to retry initialization and home all joints.

## Hardware and software

- Arduino Mega 2560
- Two analog joystick modules and a normally-open start pushbutton
- Four LEDs (red, yellow, green, blue), each with a 220–330 Ω series resistor
- Adafruit PCA9685 16-channel servo driver
- Three MG995 servos for the arm and base, and one MG90S servo for the claw
- Separate regulated servo supply sized for the servos; verify the MB102
  breadboard power supply's ratings before using it for this load
- 16×2 parallel LCD and 10 kΩ contrast potentiometer
- LCD backlight resistor if required by the module; choose its value from the
  backlight specifications (100 Ω is not suitable for every module)
- Arduino `Wire` and `LiquidCrystal` libraries, Adafruit PWM Servo Driver
  library, and [DFRobot_DF2301Q library](https://github.com/DFRobot/DFRobot_DF2301Q)
- DFRobot DF2301Q offline voice recognition sensor

Install the DFRobot library using Arduino IDE's Library Manager, or download
its ZIP and use **Sketch > Include Library > Add .ZIP Library**.

Upload [final_robot_arm.ino](./final_robot_arm.ino) to the Mega 2560.
