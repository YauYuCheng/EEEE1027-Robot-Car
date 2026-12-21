// Week 3 - Task III | Automatic obstacle detection and stopping
// Arduino Uno Rev3, LCD keypad shield, HC-SR04 and L298N
//
// Press SELECT once to start. The robot drives forward, stops and restarts automatically.
//
// LCD and ultrasonic sensor connections
#include <LiquidCrystal.h>                           // Load the library that controls the LCD keypad shield.

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);                 // Assign RS to D8, Enable to D9 and LCD data lines DB4-DB7 to D4-D7.

const byte keypadPin = A0;                           // Read the shield's buttons through analogue input A0.
const byte triggerPin = 1;                           // Use D1 to send a trigger pulse to the HC-SR04.
const byte echoPin = A5;                             // Use A5 as a digital input to measure the sensor's ECHO pulse.

// L298N motor inputs. Leave the ENA and ENB jumpers fitted.
const byte IN1 = A1;                                 // Connect A1 to the right motor's forward input.
const byte IN2 = A2;                                 // Connect A2 to the right motor's reverse input.
const byte IN3 = A3;                                 // Connect A3 to the left motor's reverse input.
const byte IN4 = A4;                                 // Connect A4 to the left motor's forward input.

// Timing and distance thresholds (ms = milliseconds, us = microseconds)
const unsigned long pingIntervalMs = 65;             // Leave at least 65 milliseconds between the starts of two measurements.
const unsigned long echoTimeoutUs = 6000;            // Allow up to 6000 microseconds (6 ms) for a complete echo pulse.
const unsigned long stopEchoUs = 35UL * 58;          // Stop at 35 cm or closer. At 58 us per cm, this is 2030 us.
const unsigned long clearEchoUs = 42UL * 58;         // Use 42 cm (2436 us) as the restart threshold to avoid rapid switching.
const byte clearReadingsRequired = 3;                // Require three clear readings in a row before restarting.
const unsigned long debounceMs = 50;                 // Require SELECT to stay pressed for 50 ms to filter out contact bounce.

// Values remembered between passes through loop()
bool started = false;                                // Keep the robot stationary until the user presses SELECT.
bool lastSelectReading = false;                      // Start with the SELECT button recorded as released.
unsigned long selectChangedAt = 0;                   // Store the time when the SELECT reading last changed.
unsigned long lastPingAt = 0UL - pingIntervalMs;     // Unsigned wraparound lets the first measurement start immediately.
bool obstacleDetected = false;                       // Begin with no obstacle recorded. Check the sensor before moving.
byte clearReadings = 0;                              // Start the consecutive clear-reading count at zero.

// Motor direction and LCD status
void setMoving(bool moving) {                        // Use true to drive forward and false to stop both motors.
  // IN2 and IN3 stay LOW. IN1 and IN4 drive both sides forward.
  digitalWrite(IN1, moving ? HIGH : LOW);            // Set IN1 HIGH to drive the right motor forward, or LOW to stop it.
  digitalWrite(IN4, moving ? HIGH : LOW);            // Set IN4 HIGH to drive the left motor forward, or LOW to stop it.

  lcd.setCursor(0, 0);                               // Move the cursor to the first column of the first LCD row.
  lcd.print(moving ? "Moving forward  " : "Obstacle: STOP  "); // Show the current state. The extra spaces erase any old characters.
}                                                    // Finish updating the motors and LCD.

// Initialisation
void setup() {                                       // Run these initialisation steps once after power-up or reset.
  const byte motorPins[] = {IN1, IN2, IN3, IN4};     // Group the four motor control pins so they can be set up together.
  for (byte pin : motorPins) {                       // Select each motor control pin in turn.
    digitalWrite(pin, LOW);                          // Set the output level to LOW before switching the pin to output mode.
    pinMode(pin, OUTPUT);                            // Let the Arduino drive this L298N input.
  }                                                  // Finish configuring the four motor pins with both motors stopped.

  digitalWrite(triggerPin, LOW);                     // Set the trigger signal LOW before enabling the output.
  pinMode(triggerPin, OUTPUT);                       // Configure D1 to send the trigger pulse.
  pinMode(echoPin, INPUT);                           // Configure A5 to receive the echo signal.

  lcd.begin(16, 2);                                  // Initialise the LCD with 16 columns and two rows.
  lcd.print("Press SELECT");                         // Prompt the user to press the SELECT button to start.
}                                                    // Finish initialisation and enter the repeating loop.

// Start the robot and check the path repeatedly
void loop() {                                        // Repeat the following steps while the Arduino is running.
  const unsigned long now = millis();                // Read the time in milliseconds since startup for this pass.
  const bool firstReading = !started;                // Remember whether this pass began before the robot was started.

  if (firstReading) {                                // Check the keypad only while waiting for the initial start command.
    const int keypadValue = analogRead(keypadPin);   // Read the keypad voltage on A0 as a number from 0 to 1023.
    const bool selectReading = keypadValue >= 600 && keypadValue < 800; // Treat readings from 600 through 799 as a SELECT press.

    if (selectReading != lastSelectReading) {        // Check whether SELECT has changed between pressed and released.
      lastSelectReading = selectReading;             // Save the new button state for comparison on the next pass.
      selectChangedAt = now;                         // Restart the 50 ms stability timer at the moment of the change.
    }                                                // Finish recording the button change.

    if (!selectReading || now - selectChangedAt < debounceMs) return; // Skip this pass unless SELECT has stayed pressed for at least 50 ms.

    started = true;                                  // Start automatic operation. Later SELECT presses do not stop it.
  }                                                  // Finish the one-time start check.

  // Measure how long the sound takes to travel to the object and back.
  if (now - lastPingAt < pingIntervalMs) return;     // Skip this pass if fewer than 65 ms have elapsed since the last ping.
  lastPingAt = now;                                  // Record when this measurement starts.

  digitalWrite(triggerPin, HIGH);                    // Raise TRIG to begin a new measurement.
  delayMicroseconds(10);                             // Hold TRIG HIGH for 10 microseconds.
  digitalWrite(triggerPin, LOW);                     // Lower TRIG to complete the pulse and let the sensor send ultrasound.
  const unsigned long echoUs = pulseIn(echoPin, HIGH, echoTimeoutUs); // Measure ECHO's HIGH duration in microseconds. A timeout returns zero.
  const bool wasBlocked = obstacleDetected;          // Save the previous obstacle state so a change can be detected later.

  // Stop at 35 cm. Once stopped, wait for three consecutive clear readings.
  if (echoUs != 0 && echoUs <= stopEchoUs) {         // Check for a nonzero echo corresponding to 35 cm or less.
    obstacleDetected = true;                         // Mark the path as blocked so the motors will stop.
    clearReadings = 0;                               // Discard earlier clear readings because an obstacle was detected.
  } else if (obstacleDetected) {                     // If already stopped, check whether there is enough room to restart.
    if (echoUs == 0 || echoUs >= clearEchoUs) {      // Count an echo at 42 cm or farther, or a timeout, as clear.
      clearReadings++;                               // Add one to the number of consecutive clear readings.
      if (clearReadings >= clearReadingsRequired) {  // Check whether three clear readings have been received in a row.
        obstacleDetected = false;                    // Mark the path as clear so both motors can restart.
        clearReadings = 0;                           // Reset the count for the next time the robot stops.
      }                                              // Finish handling the third consecutive clear reading.
    } else {                                         // A reading above 35 cm but below 42 cm is too close to restart.
      clearReadings = 0;                             // Reset the count because the clear readings were interrupted.
    }                                                // Finish checking whether this reading counts as clear.
  }                                                  // Finish deciding whether the robot should remain stopped.

  if (firstReading || obstacleDetected != wasBlocked) { // Update the outputs on the first measurement or when the state changes.
    setMoving(!obstacleDetected);                    // Invert the blocked flag so a clear path means move and a blocked path means stop.
  }                                                  // Finish the motor and display update.
}                                                    // Begin the next pass through the loop.

