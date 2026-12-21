// Week 3 - Task IV | Bluetooth control | Arduino Uno Rev3
// Manual driving only. The driver must watch the path and stop the robot.
//
// WIRING WITH THE OPTIONAL 1 kOhm SERIES RESISTOR
// Switch off the robot before changing wires. Disconnect the middle IR output from D13.
// Connect one end of the 1 kOhm resistor to HC-05 TXD and the other end to Uno D13.
// This limits current if both ends briefly drive the line, for example during reset.
// Leave RXD open. Do not add a resistor from D13 to ground or connect RXD to D1.
// The divider on lecture slide 35 applies only when a 5 V Arduino TX drives HC-05 RXD.
// Connect HC-05 GND to Uno GND. The signal resistor does not regulate VCC.
// Use regulated 3.3 V for a 3.3 V-only supply input. Use 5 V only for a 5 V-rated breakout.
// Keep the L298N ENA and ENB jumpers fitted. Leave D1 unconnected.
//
// PHONE CONTROLS
// Repeat uppercase F, B, L or R while moving. Send S to stop, including on button release.
// If the phone stops repeating a movement command, the motors stop after one second.
// Test with the wheels raised before placing the robot on the ground.

// Libraries and wiring
#include <LiquidCrystal.h>                            // Control the 16 x 2 LCD on the keypad shield.
#include <SoftwareSerial.h>                           // Receive serial data on D13 instead of the Uno's D0 pin.

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);                  // Connect the LCD's RS, E and four data lines to these digital pins.
SoftwareSerial bluetooth(13, 1);                      // D13 receives HC-05 data. D1 is the unused TX pin required by SoftwareSerial.

#define IN1 A1                                        // Right motor, forward input on A1.
#define IN2 A2                                        // Right motor, reverse input on A2.
#define IN3 A3                                        // Left motor, reverse input on A3.
#define IN4 A4                                        // Left motor, forward input on A4.

// Bluetooth settings
const unsigned long bluetoothBaud = 9600;             // Match the HC-05 data rate of 9600 bits per second.
const unsigned long manualCommandTimeoutMs = 1000;    // Stop when no driving command has arrived for one second.

char manualCommand = 0;                               // Zero means there is no pending movement request.
unsigned long lastManualCommand = 0;                  // Remember when the last movement command arrived, in milliseconds.

// Set the drive direction
void driveMotors(int leftDirection, int rightDirection) { // Set both sides using +1 for forward, -1 for reverse and 0 for stop.
  static int previousLeft = 0;                        // Remember the left direction across calls.
  static int previousRight = 0;                       // Remember the right direction across calls.

  if (leftDirection == previousLeft &&                // Check whether the requested left direction stayed the same.
      rightDirection == previousRight) {              // Skip the update only if the right side also stayed the same.
    return;                                           // Keep driving without briefly stopping the motors.
  }                                                   // End the repeated-command check.

  digitalWrite(IN1, LOW);                             // Switch off the right forward input.
  digitalWrite(IN2, LOW);                             // Switch off the right reverse input.
  digitalWrite(IN3, LOW);                             // Switch off the left reverse input.
  digitalWrite(IN4, LOW);                             // Switch off the left forward input.

  if (previousLeft != 0 ||                            // Check whether the left side was moving previously.
      previousRight != 0) {                           // A moving right side also requires a short pause.
    delay(5);                                         // Allow 5 ms for the previous motor drive to switch off.
  }                                                   // End the switching delay.

  digitalWrite(IN1, rightDirection > 0 ? HIGH : LOW); // Set IN1 high only for right-side forward motion.
  digitalWrite(IN2, rightDirection < 0 ? HIGH : LOW); // Set IN2 high only for right-side reverse motion.
  digitalWrite(IN3, leftDirection < 0 ? HIGH : LOW);  // Set IN3 high only for left-side reverse motion.
  digitalWrite(IN4, leftDirection > 0 ? HIGH : LOW);  // Set IN4 high only for left-side forward motion.

  previousLeft = leftDirection;                       // Save the new left direction for the next command.
  previousRight = rightDirection;                     // Save the new right direction for the next command.
}                                                     // Finish updating the motor driver.

// Read Bluetooth commands
void readBluetooth(unsigned long now) {               // Read commands received from the phone through the HC-05.
  while (bluetooth.available() > 0) {                 // Process every byte waiting in the Bluetooth buffer.
    const char command = bluetooth.read();            // Read one character from D13.
    switch (command) {                                // Check which uppercase command the phone sent.
      case 'F':                                       // F requests forward motion.
      case 'B':                                       // B requests reverse motion.
      case 'L':                                       // L requests a left pivot.
      case 'R':                                       // R requests a right pivot. All four use the same storage steps.
        manualCommand = command;                      // Save the latest direction for the driving routine.
        lastManualCommand = now;                      // Refresh the one-second timeout for a valid movement request.
        break;                                        // Finish handling this movement character.
      case 'S':                                       // S requests an immediate stop.
        manualCommand = 0;                            // Forget the previous movement request.
        driveMotors(0, 0);                            // Stop both sides as soon as the phone sends S.
        break;                                        // Finish handling the stop request.
    }                                                 // Ignore any other character, including line endings.
  }                                                   // Finish processing the queued Bluetooth data.
}                                                     // Return to the main loop.

// Translate commands into wheel movement
void driveManually() {                                // Convert the stored letter into left and right motor directions.
  switch (manualCommand) {                            // Select the movement that matches the phone command.
    case 'F': driveMotors(1, 1); break;               // Drive both sides forward.
    case 'B': driveMotors(-1, -1); break;             // Reverse both sides.
    case 'L': driveMotors(-1, 1); break;              // Reverse the left side and drive the right side forward.
    case 'R': driveMotors(1, -1); break;              // Drive the left side forward and reverse the right side.
  }                                                   // Finish selecting the motor directions.
}                                                     // Finish applying the phone command.

// Initialise the robot
void setup() {                                        // Run the startup steps once after power-up or reset.
  const byte motorPins[] = {IN1, IN2, IN3, IN4};      // Group the four L298N control pins together.
  for (byte pin : motorPins) {                        // Configure each of the four motor pins in turn.
    digitalWrite(pin, LOW);                           // Set its initial level low before enabling the output.
    pinMode(pin, OUTPUT);                             // Let the Uno drive this motor input.
  }                                                   // Finish initialising all four motor signals.

  bluetooth.begin(bluetoothBaud);                     // Listen for the HC-05 on D13 at 9600 baud.

  lcd.begin(16, 2);                                   // Initialise a display with 16 columns and two rows.
  lcd.print("Bluetooth manual");                      // Show the operating mode on the first row.
  lcd.setCursor(0, 1);                                // Move to the first column of the second row.
  lcd.print("HC-05 on D13");                          // Display the Bluetooth receive pin as a wiring reminder.
}                                                     // Finish startup with the motors stopped.

// Respond to the phone and stop if commands cease.
void loop() {                                         // Repeat these checks as long as the Uno has power.
  const unsigned long now = millis();                 // Read the clock once so all checks use the same time.
  readBluetooth(now);                                 // Handle incoming commands before updating the motors.

  if (manualCommand != 0 && now - lastManualCommand >= manualCommandTimeoutMs) { // Check whether the last movement command is at least one second old.
    manualCommand = 0;                                // Cancel the expired movement request.
    driveMotors(0, 0);                                // Stop both sides if the phone stops sending movement commands.
  }                                                   // Finish checking the command timeout.

  if (manualCommand != 0) {                           // Drive only while a movement request is still valid.
    driveManually();                                  // Apply the most recent valid movement request.
  }                                                   // Finish checking whether movement is allowed.
}                                                     // Start the next pass through the main loop.
