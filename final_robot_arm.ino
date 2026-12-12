// Final Project: Robot Arm Controller with Dual Joysticks and LCD Display
// Author: Ryan Stevens
// Date: 12/11/2026
//
// Controls a robotic arm using two joysticks and displays status on an LCD.
// Uses the PCA9685 PWM driver to control servo motors for the arm's base, lift, reach, and claw.
// Supports start button interrupt, LED indicators, and an LCD for system status.
//
// Mega 2560 PIN connections:
// Joystick 1: X A0 (reach), Y A1 (lift), button D6.
// Joystick 2: X A2 (pan), Y A3 (claw), button D7.
// Start/reset button: D2 to GND.
// LEDs: blue D48, green D49, yellow D50, red D51.
// PCA9685: SDA D20, SCL D21; channels 0 pan, 1 lift, 2 reach, 3 claw.
// DF2301Q voice sensor: Serial2 RX D17, TX D16.
// 16x2 LCD: RS D13, E D12, data D4 D11, D5 D10, D6 D9, D7 D8.


#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <LiquidCrystal.h>
#include "DFRobot_DF2301Q.h"

#if !defined(__AVR_ATmega2560__)
#error "GPIO requires an Arduino Mega 2560 (ATmega2560)."
#endif

Adafruit_PWMServoDriver pwm; // Default I2C address 0x40

// Servo pulse width limits for PCA9685 (in microseconds)
#define SERVO_MIN 100
#define SERVO_MAX 500

// PCA9685 Channel Assignments (named by physical action)
const int CH_BASE_PAN  = 0;  // Rotate left/right
const int CH_ARM_LIFT  = 1;  // Lift arm up/down
const int CH_ARM_REACH = 2;  // Reach forward/back
const int CH_CLAW_GRIP = 3;  // Open/close claw

// Controller 1 Pins (Arm Positioning: Lift & Reach)
const uint8_t JOY1_X_CHANNEL = 0; // A0: Left/Right -> Reach forward/back
const uint8_t JOY1_Y_CHANNEL = 1; // A1: Up/Down    -> Lift arm up/down
const uint8_t JOY1_SW_BIT = PH3; // D6: reset lift and reach to home

// Controller 2 Pins (Base & End-Effector: Pan & Claw)
const uint8_t JOY2_X_CHANNEL = 2; // A2: Left/Right -> Rotate (pan) left/right
const uint8_t JOY2_Y_CHANNEL = 3; // A3: Up/Down    -> Open/close claw
const uint8_t JOY2_SW_BIT = PH4; // D7: reset pan and claw to home
const int START_SW_PIN = 2; // D2, used to select the external interrupt
const uint8_t START_SW_BIT = PE4; // D2 input on port E

// Mega 2560 LED port bits: D48/D49 on PORTL, D50/D51 on PORTB.
const uint8_t BLUE_LED_BIT = PL1; // Blue LED on PORTL bit 1
const uint8_t GREEN_LED_BIT = PL0; // Green LED on PORTL bit 0
const uint8_t YELLOW_LED_BIT = PB3; // Yellow LED on PORTB bit 3
const uint8_t RED_LED_BIT = PB2; // Red LED on PORTB bit 2

// Servo Angle Limits & Home Positions
const int PAN_MIN   = 0,  PAN_MAX   = 180, PAN_HOME   = 90;
const int LIFT_MIN  = 80, LIFT_MAX  = 105, LIFT_HOME  = 90;
const int REACH_MIN = 70, REACH_MAX = 125, REACH_HOME = 90;
const int CLAW_MIN  = 10, CLAW_MAX  = 110, CLAW_HOME  = 60;

// System Settings
const int JOY_CENTER = 512;
const int DEADZONE = 40;
const float MAX_SPEED = 8.0; // Max degrees per update cycle
const int UPDATE_INTERVAL = 20; // ms between updates (50 Hz)
const unsigned long WARNING_FLASH_INTERVAL_MS = 250UL;
const unsigned long BUTTON_DEBOUNCE_MS = 220UL;
const unsigned long VOICE_RX_IDLE_MS = 20UL;
const unsigned long VOICE_CLAW_STEP_INTERVAL_MS = 1000UL;
const float VOICE_CLAW_STEP = 10.0;

// LCD Display
const int RS = 13, EN = 12, D4 = 11, D5 = 10, D6 = 9, D7 = 8;
const int LCD_COLUMNS = 16;
const int LCD_ROWS = 2;
LiquidCrystal lcd(RS, EN, D4, D5, D6, D7); // RS, E, D4, D5, D6, D7

// DF2301Q UART on Mega Serial2 (RX2 D17, TX2 D16).
DFRobot_DF2301Q_UART VoiceSensor(&Serial2);
bool voiceSensorReady = false;
int voiceBytesAvailable = 0;
unsigned long lastVoiceByteTime = 0;
int voiceClawDirection = 0;
unsigned long lastVoiceClawStep = 0;

enum ControllerState {
  STATE_OFF,
  STATE_ON,
  STATE_FATAL
};

// Current Servo Angles
float panAngle   = PAN_HOME;
float liftAngle  = LIFT_HOME;
float reachAngle = REACH_HOME;
float clawAngle  = CLAW_HOME;

// Button State Tracking
bool lastJoy1Button = HIGH;
bool lastJoy2Button = HIGH;
volatile bool startRequested = false;
volatile unsigned long lastStartPressMs = 0;
bool lastStartPinLow = false;
ControllerState controllerState = STATE_OFF; // Initial state of the controller is OFF
bool warningActive = false;
bool warningLedOn = false;
unsigned long lastWarningToggle = 0;
bool voiceLimitWarning = false;
unsigned long voiceLimitWarningStarted = 0;

unsigned long lastUpdate = 0;

bool writeServoAngle(int channel, int angle);
uint16_t readJoystickAxis(uint8_t channel);
float joystickToSpeed(int raw);
void startButtonISR();
bool initializeDriverAndHomeArm();
void setOffLedState();
void setOnLedState();
void enterFatalError(const char* reason);
void updateWarningLed(bool outOfRange, unsigned long now);
void logJoystickAngles(unsigned long timestamp);
bool logOutOfRangeAngle(unsigned long timestamp, const char* joint, float angle,
                        int minAngle, int maxAngle);
void listenVoiceCommand();
void moveVoiceJoint(float &angle, int channel, float delta, int minAngle,
                    int maxAngle, const char* joint);
void customDelay(unsigned long durationMs);

// Configures pins, LEDs and the D18 interrupt, then initializes the PCA9685 and homes the arm.
void setup() {
  Serial.begin(9600); // Initialize Serial for debugging output to Serial Monitor
  Serial2.begin(DF2301Q_UART_BAUDRATE); // Initialize Serial2 for voice sensor communication

  Serial.println("PCA9685 Dual-Joystick Robot Arm Controller");

  DDRH &= ~(_BV(JOY1_SW_BIT) | _BV(JOY2_SW_BIT));
  PORTH |= _BV(JOY1_SW_BIT) | _BV(JOY2_SW_BIT);
  DDRE &= ~_BV(START_SW_BIT);
  PORTE |= _BV(START_SW_BIT);

  DDRL |= _BV(BLUE_LED_BIT) | _BV(GREEN_LED_BIT); // Set blue and green LED pins as outputs
  DDRB |= _BV(YELLOW_LED_BIT) | _BV(RED_LED_BIT); // Set yellow and red LED pins as outputs
  setOffLedState();

  ADMUX = _BV(REFS0); // AVCC reference, right-adjusted result
  ADCSRB &= ~_BV(MUX5); // Select ADC channels 0-7
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0); // Enable ADC, prescaler 128

  // Debounce the start button using the ISR and polling backup.
  attachInterrupt(digitalPinToInterrupt(START_SW_PIN), startButtonISR, FALLING); // Attach interrupt to D18 (START_SW_PIN) for falling edge detection

  voiceSensorReady = VoiceSensor.begin();
  if (voiceSensorReady) {
    customDelay(100);
    VoiceSensor.settingCMD(DF2301Q_UART_MSG_CMD_SET_VOLUME, 5);
    VoiceSensor.settingCMD(DF2301Q_UART_MSG_CMD_SET_MUTE, 0);
    Serial.println("Voice UART initialized; sensor connection is not verified.");
  } else {
    Serial.println("Voice UART initialization failed; voice polling disabled.");
  }

  if (!initializeDriverAndHomeArm()) return;

  Serial.println("Arm homed. Blue LED on. Press D18 to activate joysticks.");

  // Initialize the LCD
  lcd.begin(LCD_COLUMNS, LCD_ROWS);
  lcd.clear();
  lcd.setCursor(0, 0); // Move to the second row
  lcd.print("System Ready");

}

// Handles the D18 toggle, joystick home buttons, and rate-limited joystick servo control.
void loop() {
  bool startWasRequested;
  noInterrupts();
  startWasRequested = startRequested;
  startRequested = false;
  interrupts();

  unsigned long now = millis();

  if (controllerState != STATE_ON) {
    while (Serial2.available()) Serial2.read();
    voiceBytesAvailable = 0;
  }

  // Polling backup: catches D18 presses if the interrupt edge is missed.
  // Shares the ISR debounce timestamp so one press never toggles twice.
  bool startPinLow = (PINE & _BV(START_SW_BIT)) == 0;
  if (startPinLow && !lastStartPinLow) {
    noInterrupts();
    if (now - lastStartPressMs >= BUTTON_DEBOUNCE_MS && !startRequested) {
      lastStartPressMs = now;
      startWasRequested = true;
      Serial.println("D18 press detected by polling backup.");
    }
    interrupts();
  }
  lastStartPinLow = startPinLow;

  // Check for fatal error state and handle reset if requested.
  if (controllerState == STATE_FATAL) {
    // If the system is in a fatal error state, only a start button press can attempt a reset.
    if (startWasRequested) {
      Serial.println("Fatal reset requested; retrying PCA9685 and homing arm.");
      // Attempt to reinitialize the driver and home the arm.
      if (initializeDriverAndHomeArm()) {
        setOffLedState();
        Serial.println("Reset successful. Arm homed; blue LED on.");
      }
    }
    // Update the warning LED to indicate the fatal error state.
    updateWarningLed(false, now);
    return;
  }

  // Controller 1 Button: Snap Lift & Reach to home
  bool joy1Button = (PINH & _BV(JOY1_SW_BIT)) != 0;
  if (joy1Button == LOW && lastJoy1Button == HIGH) {
    liftAngle  = LIFT_HOME;
    reachAngle = REACH_HOME;
    if (!writeServoAngle(CH_ARM_LIFT, (int)liftAngle) ||
        !writeServoAngle(CH_ARM_REACH, (int)reachAngle)) {
      enterFatalError("PCA9685 servo output failed while homing lift/reach");
      //   setOffLedState();
      //   startWasRequested = false;
      //   Serial.println("Press reset.");
      return;
    }
    Serial.println(">> Arm (Lift/Reach) Homed");
  }
  lastJoy1Button = joy1Button;

  // Controller 2 Button: Snap Pan & Claw to home
  bool joy2Button = (PINH & _BV(JOY2_SW_BIT)) != 0;
  if (joy2Button == LOW && lastJoy2Button == HIGH) {
    voiceClawDirection = 0;
    panAngle  = PAN_HOME;
    clawAngle = CLAW_HOME;
    if (!writeServoAngle(CH_BASE_PAN, (int)panAngle) ||
        !writeServoAngle(CH_CLAW_GRIP, (int)clawAngle)) {
      enterFatalError("PCA9685 servo output failed while homing pan/claw");
      //   setOffLedState();
      //   startWasRequested = false;
      //   Serial.println("Press Reset.");
      return;
    }
    Serial.println(">> Base/Claw (Pan/Grip) Homed");
  }
  lastJoy2Button = joy2Button;

  if (startWasRequested) {
    if (controllerState == STATE_OFF) {
      setOnLedState();
      Serial.println("Button pressed: System ACTIVE."); // Green LED on; joysticks enabled.
      lcd.clear();
      lcd.setCursor(0, 0); // Move to the second row
      lcd.print("System ON");
    } else if (controllerState == STATE_ON) {
      setOffLedState();
      Serial.println("Button pressed: System OFF"); // Green LED off; joysticks disabled.
      lcd.clear();
      lcd.setCursor(0, 0); // Move to the second row
      lcd.print("System OFF");
    }
  }

  if (controllerState != STATE_ON) {
    updateWarningLed(false, now);
    return;
  }

  if (voiceSensorReady) {
    int available = Serial2.available();
    if (available != voiceBytesAvailable) {
      voiceBytesAvailable = available;
      lastVoiceByteTime = now;
    } else if (available > 0 && now - lastVoiceByteTime >= VOICE_RX_IDLE_MS) {
      // The library parser requires a complete packet in its receive buffer.
      listenVoiceCommand();
      voiceBytesAvailable = 0;
      if (controllerState == STATE_FATAL) return;
      now = millis();
    }
  }

  // Rate-limited servo updates
  if (now - lastUpdate < UPDATE_INTERVAL) return;
  lastUpdate = now;

  // 1. Read Raw Joystick Inputs
  int rawJoy1X = readJoystickAxis(JOY1_X_CHANNEL); // Reach
  int rawJoy1Y = readJoystickAxis(JOY1_Y_CHANNEL); // Lift
  int rawJoy2X = readJoystickAxis(JOY2_X_CHANNEL); // Pan
  int rawJoy2Y = readJoystickAxis(JOY2_Y_CHANNEL); // Claw

  // 2. Map Inputs to Action Speeds (negate a call if physical direction is reversed)
  float reachSpeed = joystickToSpeed(rawJoy1X);
  float liftSpeed  = joystickToSpeed(rawJoy1Y);
  float panSpeed   = joystickToSpeed(rawJoy2X);
  float clawSpeed  = joystickToSpeed(rawJoy2Y);

  if (clawSpeed != 0.0) voiceClawDirection = 0;

  // 3. Update & Clamp Angles
  float requestedReach = reachAngle + reachSpeed;
  float requestedLift  = liftAngle  + liftSpeed;
  float requestedPan   = panAngle   + panSpeed;
  float requestedClaw  = clawAngle  + clawSpeed;

  // Clamp requested angles to their respective limits before applying voice control
  if (voiceClawDirection != 0 && now - lastVoiceClawStep >= VOICE_CLAW_STEP_INTERVAL_MS) {
    requestedClaw = constrain(clawAngle + voiceClawDirection * VOICE_CLAW_STEP,
                             CLAW_MIN, CLAW_MAX);
    lastVoiceClawStep = now;
    if (requestedClaw == CLAW_MIN || requestedClaw == CLAW_MAX) {
      voiceClawDirection = 0;
    }
  }
  
  reachAngle = constrain(requestedReach, REACH_MIN, REACH_MAX);
  liftAngle  = constrain(requestedLift,  LIFT_MIN,  LIFT_MAX);
  panAngle   = constrain(requestedPan,   PAN_MIN,   PAN_MAX);
  clawAngle  = constrain(requestedClaw,  CLAW_MIN,  CLAW_MAX);

  // 4. Write Positions to PCA9685
  if (!writeServoAngle(CH_ARM_REACH, (int)reachAngle) ||
      !writeServoAngle(CH_ARM_LIFT, (int)liftAngle) ||
      !writeServoAngle(CH_BASE_PAN, (int)panAngle) ||
      !writeServoAngle(CH_CLAW_GRIP, (int)clawAngle)) {
    enterFatalError("PCA9685 servo output write failed");
    updateWarningLed(false, now);
    return;
  }

  // Log any angles that are out of range and update the warning LED accordingly
  bool angleOutOfRange = false;
  angleOutOfRange |= logOutOfRangeAngle(now, "Reach", requestedReach, REACH_MIN, REACH_MAX);
  angleOutOfRange |= logOutOfRangeAngle(now, "Lift", requestedLift, LIFT_MIN, LIFT_MAX);
  angleOutOfRange |= logOutOfRangeAngle(now, "Pan", requestedPan, PAN_MIN, PAN_MAX);
  angleOutOfRange |= logOutOfRangeAngle(now, "Claw", requestedClaw, CLAW_MIN, CLAW_MAX);
  if (voiceLimitWarning && now - voiceLimitWarningStarted >= 2 * WARNING_FLASH_INTERVAL_MS) {
    voiceLimitWarning = false;
  }
  updateWarningLed(angleOutOfRange || voiceLimitWarning, now);

  if (reachSpeed != 0.0 || liftSpeed != 0.0 || panSpeed != 0.0 || clawSpeed != 0.0) {
    logJoystickAngles(now);
  }
}

// Starts the PCA9685 and moves all joints to HOME; returns false (fatal state) on failure.
bool initializeDriverAndHomeArm() {
  if (!pwm.begin()) {
    enterFatalError("PCA9685 initialization failed or device not found");
    return false;
  }
  pwm.setPWMFreq(50);

  panAngle   = PAN_HOME;
  liftAngle  = LIFT_HOME;
  reachAngle = REACH_HOME;
  clawAngle  = CLAW_HOME;

  // Clamp angles to their respective limits before writing to the servos
  if (!writeServoAngle(CH_BASE_PAN, (int)panAngle) ||
      !writeServoAngle(CH_ARM_LIFT, (int)liftAngle) ||
      !writeServoAngle(CH_ARM_REACH, (int)reachAngle) ||
      !writeServoAngle(CH_CLAW_GRIP, (int)clawAngle)) {
    enterFatalError("PCA9685 servo output failed while homing all joints");
    return false;
  }
  return true;
}

// Enters the WAIT state: blue LED on, all others off, joysticks ignored.
void setOffLedState() {
  controllerState = STATE_OFF;
  PORTL = (PORTL & ~(_BV(BLUE_LED_BIT) | _BV(GREEN_LED_BIT))) | _BV(BLUE_LED_BIT); // Turn on blue LED and turn off green LED
  PORTB &= ~(_BV(YELLOW_LED_BIT) | _BV(RED_LED_BIT)); // Turn off yellow and red LEDs
  warningActive = false;
  warningLedOn = false;
  voiceLimitWarning = false;
  voiceClawDirection = 0;
}

// Enters the ACTIVE state: green LED on, all others off, joysticks enabled.
void setOnLedState() {
  controllerState = STATE_ON;
  PORTL = (PORTL & ~(_BV(BLUE_LED_BIT) | _BV(GREEN_LED_BIT))) | _BV(GREEN_LED_BIT); // Turn on green LED and turn off blue LED
  PORTB &= ~(_BV(YELLOW_LED_BIT) | _BV(RED_LED_BIT)); // Turn off yellow and red LEDs
  warningActive = false;
  warningLedOn = false;
  voiceLimitWarning = false;
  voiceClawDirection = 0;
}

// Enters the FATAL state: red LED on and prints the reason; D18 retries init and homing.
void enterFatalError(const char* reason) {
  controllerState = STATE_FATAL;
  PORTL &= ~(_BV(BLUE_LED_BIT) | _BV(GREEN_LED_BIT)); // Turn off blue and green LEDs
  PORTB = (PORTB & ~(_BV(YELLOW_LED_BIT) | _BV(RED_LED_BIT))) | _BV(RED_LED_BIT); // Turn on red LED and turn off yellow LED
  warningActive = false;
  warningLedOn = false;
  voiceLimitWarning = false;
  voiceClawDirection = 0;
  Serial.print("FATAL: ");
  Serial.println(reason);
  Serial.println("Press D18 to retry initialization and home the arm.");
}

// Flashes the yellow LED without blocking while an angle is out of range; turns it off otherwise.
void updateWarningLed(bool outOfRange, unsigned long now) {
  // Update the warning LED based on whether an angle is out of range and the current time.
  if (!outOfRange) {
    warningActive = false;
    warningLedOn = false;
    PORTB &= ~_BV(YELLOW_LED_BIT);
    return;
  }

  // If the warning is active, we will flash the yellow LED at the specified interval.
  if (!warningActive) {
    warningActive = true;
    warningLedOn = true;
    lastWarningToggle = now;
    PORTB |= _BV(YELLOW_LED_BIT); // Turn on yellow LED
  } else if (now - lastWarningToggle >= WARNING_FLASH_INTERVAL_MS) {
    warningLedOn = !warningLedOn;
    lastWarningToggle = now;
    // Toggle the yellow LED state based on the warningLedOn flag.
    if (warningLedOn) {
      PORTB |= _BV(YELLOW_LED_BIT); // Turn on yellow LED
    } else {
      PORTB &= ~_BV(YELLOW_LED_BIT); // Turn off yellow LED
    }
  }
}

// Prints the current lift, reach, pan and claw angles with a timestamp.
void logJoystickAngles(unsigned long timestamp) {
  Serial.print("["); Serial.print(timestamp); Serial.print(" ms] ");
  Serial.print("Lift: ");  Serial.print((int)liftAngle);
  Serial.print("° Reach: "); Serial.print((int)reachAngle);
  Serial.print("° Pan: ");   Serial.print((int)panAngle);
  Serial.print("° Claw: ");  Serial.print((int)clawAngle);
  Serial.println("°");
}

// Prints a warning and returns true if the requested angle is outside [minAngle, maxAngle].
bool logOutOfRangeAngle(unsigned long timestamp, const char* joint, float angle,
                        int minAngle, int maxAngle) {
  if (angle >= minAngle && angle <= maxAngle) return false;
  Serial.print("["); Serial.print(timestamp); Serial.print(" ms] WARNING: ");
  Serial.print(joint); Serial.print(" requested angle "); Serial.print(angle);
  Serial.print(" outside limits "); Serial.print(minAngle);
  Serial.print("-"); Serial.println(maxAngle);
  return true;
}

// Converts an angle (0-180) to a PWM pulse and writes it; returns false on I2C failure.
bool writeServoAngle(int channel, int angle) {
  int pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  // Display on LCD the current angle for the specified servo channel.
  lcd.setCursor(0, 1);
  lcd.print("Ch"); lcd.print(channel); lcd.print(": "); lcd.print(angle); lcd.print("   ");
  return pwm.setPWM(channel, 0, pulse) == 0;
}

// D18 falling-edge ISR: latches a debounced start/toggle request for loop() to handle.
void startButtonISR() {
  unsigned long now = millis();
  if (now - lastStartPressMs >= BUTTON_DEBOUNCE_MS) {
    lastStartPressMs = now;
    startRequested = true;
  }
}

// Reads one of the joystick ADC channels (0-3) as a 10-bit value.
uint16_t readJoystickAxis(uint8_t channel) {
  ADMUX = _BV(REFS0) | channel;
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {
  }
  return ADC;
}

// Maps a raw analog reading to a signed speed (deg/update) with a center deadzone.
float joystickToSpeed(int raw) {
  int offset = raw - JOY_CENTER;
  if (abs(offset) < DEADZONE) return 0.0;

  float adjusted;
  if (offset > 0) {
    adjusted = (float)(offset - DEADZONE) / (float)(JOY_CENTER - DEADZONE);
  } else {
    adjusted = (float)(offset + DEADZONE) / (float)(JOY_CENTER - DEADZONE);
  }
  return adjusted * MAX_SPEED;
}

// Blocking wait; interrupts must remain enabled for millis() to advance.
void customDelay(unsigned long durationMs) {
  unsigned long started = millis();
  while (millis() - started < durationMs) {
  }
}

// Listens for a voice command and executes the corresponding action.
void listenVoiceCommand() {
  uint8_t commandID = VoiceSensor.getCMDID();
  if (commandID == 0) return;

  Serial.print("["); Serial.print(millis()); Serial.print(" ms] Voice command received: ");
  Serial.println(commandID);

  // Handle voice commands based on the command ID.
  switch (commandID) {
    case 2: // Wake up word just acknowledges the command
      break;
    case 5: // Open Claw
    case 6: // Close Claw
      voiceClawDirection = commandID == 5 ? 5 : -5; // Set claw direction based on command ID (5 or 6)
      lastVoiceClawStep = millis();
      break;
    case 8:  // Move reach backward
      moveVoiceJoint(reachAngle, CH_ARM_REACH, -30.0, REACH_MIN, REACH_MAX, "Reach"); 
      break;
    case 7:  // Move reach forward
      moveVoiceJoint(reachAngle, CH_ARM_REACH,  30.0, REACH_MIN, REACH_MAX, "Reach"); 
      break;
    case 9:  // Move lift down
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, -15.0, LIFT_MIN, LIFT_MAX, "Lift"); 
      break;
    case 10: // Move lift up
      moveVoiceJoint(liftAngle, CH_ARM_LIFT,  15.0, LIFT_MIN, LIFT_MAX, "Lift"); 
      break;
    case 11: // Custom sequence 1 - Let's Dance
      moveVoiceJoint(liftAngle, CH_ARM_LIFT,  30.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(liftAngle, CH_ARM_LIFT,  -20.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(panAngle, CH_BASE_PAN, -45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(500);
      moveVoiceJoint(reachAngle, CH_ARM_REACH,  -20.0, REACH_MIN, REACH_MAX, "Reach");
      customDelay(500);
      moveVoiceJoint(reachAngle, CH_ARM_REACH,  30.0, REACH_MIN, REACH_MAX, "Reach");
      customDelay(500);
      moveVoiceJoint(panAngle, CH_BASE_PAN, 45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(500);
      break;
    case 12: // Custom sequence 2 - Wave to everyone
      moveVoiceJoint(liftAngle, CH_ARM_LIFT,  30.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      voiceClawDirection = 5; // make claw open
      customDelay(500);
      moveVoiceJoint(panAngle, CH_BASE_PAN, 45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(1000);
      moveVoiceJoint(panAngle, CH_BASE_PAN, -45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(1000);
      moveVoiceJoint(panAngle, CH_BASE_PAN, 45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(1000);
      moveVoiceJoint(panAngle, CH_BASE_PAN, -45.0, PAN_MIN, PAN_MAX, "Pan");
      customDelay(500);
      voiceClawDirection = -5; // make claw close
      
      break;
    case 13: // Custom sequence 3 - Do you agree?
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, -45.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, 45.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, -45.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, 45.0, LIFT_MIN, LIFT_MAX, "Lift");
      customDelay(500);
      moveVoiceJoint(liftAngle, CH_ARM_LIFT, -45.0, LIFT_MIN, LIFT_MAX, "Lift");
      break;
    case 27: // Move pan left - Move left 30 degrees
      moveVoiceJoint(panAngle, CH_BASE_PAN, -30.0, PAN_MIN, PAN_MAX, "Pan"); 
      break;
    case 30: // Move pan right - Move right 30 degrees
      moveVoiceJoint(panAngle, CH_BASE_PAN,  30.0, PAN_MIN, PAN_MAX, "Pan"); 
      break;
    default: return;
  }
}

// Move a voice-controlled joint by a specified delta, respecting limits and logging warnings if out of range.
void moveVoiceJoint(float &angle, int channel, float delta, int minAngle,
                    int maxAngle, const char* joint) {
  float requestedAngle = angle + delta;
  float targetAngle = constrain(requestedAngle, minAngle, maxAngle);
  if (!writeServoAngle(channel, (int)targetAngle)) {
    enterFatalError("PCA9685 servo output failed during voice command");
    return;
  }
  angle = targetAngle;

  unsigned long now = millis();
  if (logOutOfRangeAngle(now, joint, requestedAngle, minAngle, maxAngle)) {
    voiceLimitWarning = true;
    voiceLimitWarningStarted = now;
    updateWarningLed(true, now);
  }
}