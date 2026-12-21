// Week 3 - Task 1 | Group E30 |
// Line following with a 300 cm timed stop and a 3 second pause.
// The counters reset at SELECT. To measure from the end of the ramp, start there.

// Libraries
#include <LiquidCrystal.h>                             // Load the library for the LCD keypad shield.
#include <avr/interrupt.h>                             // Enable the AVR interrupt routines used below.

// LCD keypad shield
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);                   // Set RS, Enable and data pins DB4 to DB7 in order.
const byte keypadPin = A0;                             // Read the keypad through analogue pin A0.
const int selectMin = 600;                             // Accept SELECT readings starting at 600.
const int selectMax = 800;                             // Exclude readings of 800 and above.
const unsigned long debounceInterval = 50;             // Require a stable key state for 50 milliseconds.

// L298N motor driver - leave ENA and ENB jumpers fitted
#define IN1 A1                                         // Right motor forward input.
#define IN2 A2                                         // Right motor reverse input.
#define IN3 A3                                         // Left motor reverse input.
#define IN4 A4                                         // Left motor forward input.

// Line recovery
enum RecoveryState { Following, SearchingClockwise, MovingForward }; // Define normal tracking, a clockwise search and a short straight run.
RecoveryState recoveryState = Following;               // Begin in normal line-following mode.

// Wheel encoders
#define LEFT_ENCODER 2                                 // Count left wheel pulses on D2.
#define RIGHT_ENCODER 3                                // Count right wheel pulses on D3.
volatile unsigned long leftPulses = 0;                 // The left encoder interrupt updates this count.
volatile unsigned long rightPulses = 0;                // The right encoder interrupt updates this count.

// Line sensors - order is left, middle, right
#define LEFT_IR 12                                     // Read the left IR board on D12.
#define MIDDLE_IR 13                                   // Read the middle IR sensor on D13.
#define RIGHT_IR 11                                    // Read the right IR board on D11.

#define LEFT_BLACK LOW                                 // The left sensor reads LOW on black.
#define MIDDLE_BLACK HIGH                              // The middle sensor reads HIGH on black.
#define RIGHT_BLACK LOW                                // The right sensor reads LOW on black.

// Wheel calibration from the original 650 cm test
const float wheelDiameterCm = 7.0;                     // Use a 7 cm diameter for both wheels.
const float leftPPR = 74.29;                           // Use the calibrated pulses per revolution of the left wheel.
const float rightPPR = 74.29;                          // Use the calibrated pulses per revolution of the right wheel.

// LCD and elapsed time
const unsigned long displayInterval = 100;             // Refresh the running display every 100 ms.
unsigned long startTime = 0;                           // Record when SELECT starts the run.
unsigned long finalTime = 0;                           // Save the total elapsed time at the finish.
unsigned long lastDisplayUpdate = 0;                   // Remember when the LCD last changed.
float finalDistance = 0.0;                             // Store the final wheel distance in centimetres.
bool isRunning = false;                                // Wait for SELECT at power-up.

// E30 timed stop
const float timedStopDistanceCm = 300.0;               // Group E30 stops once at an estimated 300 cm.
const unsigned long timedStopDurationMs = 3000;        // Hold the stop for 3000 ms, or 3 seconds.
enum TimedStopState { BeforeTimedStop, WaitingAtTimedStop, AfterTimedStop }; // Define the three stages of the timed stop.
TimedStopState timedStopState = BeforeTimedStop;       // Allow one timed stop during the next run.
unsigned long timedStopStartedAt = 0;                  // Save the start of the pause in milliseconds.

// SELECT button state
bool lastSelectReading = false;                        // Remember the previous raw SELECT reading.
bool selectPressed = false;                            // Store the stable SELECT state.
unsigned long lastSelectChange = 0;                    // Time the most recent change of the raw reading.

// Drive commands
void driveMotors(int leftDirection, int rightDirection) { // Use +1 for forward, -1 for reverse and 0 for stop.
  static int previousLeft = 0;                         // Remember the last request for the left side.
  static int previousRight = 0;                        // Remember the last request for the right side.

  if (leftDirection == previousLeft && rightDirection == previousRight) { // Check if both requested directions are unchanged.
    return;                                            // Avoid interrupting the motors for a repeated command.
  }                                                    // End the repeated-command check.

  digitalWrite(IN1, LOW);                              // Turn off right forward drive.
  digitalWrite(IN2, LOW);                              // Turn off right reverse drive.
  digitalWrite(IN3, LOW);                              // Turn off left reverse drive.
  digitalWrite(IN4, LOW);                              // Turn off left forward drive.
  if (previousLeft != 0 || previousRight != 0) {       // Check if either side was previously driven.
    delay(5);                                          // Pause 5 ms before applying the new command.
  }                                                    // End the switching delay.

  digitalWrite(IN1, rightDirection > 0 ? HIGH : LOW);  // Drive the right side forward for a positive request.
  digitalWrite(IN2, rightDirection < 0 ? HIGH : LOW);  // Reverse the right side for a negative request.
  digitalWrite(IN3, leftDirection < 0 ? HIGH : LOW);   // Reverse the left side for a negative request.
  digitalWrite(IN4, leftDirection > 0 ? HIGH : LOW);   // Drive the left side forward for a positive request.
  previousLeft = leftDirection;                        // Save the new left direction.
  previousRight = rightDirection;                      // Save the new right direction.
}                                                      // End the motor direction update.

// Wheel encoder interrupts
ISR(INT0_vect) {                                       // Run on each rising edge at D2.
  leftPulses++;                                        // Count one pulse from the left encoder.
}                                                      // End the left encoder interrupt.

ISR(INT1_vect) {                                       // Run on each rising edge at D3.
  rightPulses++;                                       // Count one pulse from the right encoder.
}                                                      // End the right encoder interrupt.

// Distance estimate
float calculateDistance() {                            // Estimate distance from the average wheel travel.
  unsigned long leftCount;                             // Hold a copy of the left pulse count.
  unsigned long rightCount;                            // Hold a copy of the right pulse count.

  noInterrupts();                                      // Prevent partial reads of the two counters.
  leftCount = leftPulses;                              // Copy the left counter.
  rightCount = rightPulses;                            // Copy the right counter.
  interrupts();                                        // Resume counting pulses.

  float wheelCircumference = 3.14159 * wheelDiameterCm; // Compute the distance per turn as pi times diameter.
  float leftDistance = leftCount * wheelCircumference / leftPPR; // Convert left pulses to revolutions, then centimetres.
  float rightDistance = rightCount * wheelCircumference / rightPPR; // Convert right pulses to revolutions, then centimetres.
  return (leftDistance + rightDistance) / 2.0;         // Average the two distances, including wheel travel during pivots.
}                                                      // End the distance calculation.

// LCD output
void clearLCDRow(byte row) {                           // Erase one row of the LCD.
  lcd.setCursor(0, row);                               // Move to the first character on the selected row.
  lcd.print("                ");                       // Overwrite all 16 characters with spaces.
  lcd.setCursor(0, row);                               // Return to the start of the cleared row.
}                                                      // End the row clearing routine.

void displayRunning(bool leftBlack, bool middleBlack, bool rightBlack) { // Show sensor readings, elapsed time and distance.
  unsigned long elapsedTime = millis() - startTime;    // Include all pauses in the elapsed time.
  float distance = calculateDistance();                // Get the latest distance estimate.

  clearLCDRow(0);                                      // Clear the first LCD row.
  if (timedStopState == WaitingAtTimedStop) {          // Check whether the prescribed stop is active.
    lcd.print("STOP");                                 // Show STOP in place of the sensor pattern.
  } else {                                             // Otherwise show the three sensor readings.
    lcd.print(leftBlack ? 'B' : 'W');                  // Display B for black or W for white on the left.
    lcd.print(middleBlack ? 'B' : 'W');                // Display the middle sensor colour.
    lcd.print(rightBlack ? 'B' : 'W');                 // Display the right sensor colour.
  }                                                    // End the sensor display selection.
  lcd.print(" T:");                                    // Label the time field.
  lcd.print(elapsedTime / 1000);                       // Write whole seconds.
  lcd.print('.');                                      // Write the decimal point.
  lcd.print((elapsedTime % 1000) / 100);               // Extract tenths of a second from the remaining milliseconds.
  lcd.print("s");                                      // Show the time unit.

  clearLCDRow(1);                                      // Clear the second LCD row.
  lcd.print("Dist:");                                  // Label the distance field.
  lcd.print(distance, 1);                              // Show the distance to one decimal place.
  lcd.print("cm");                                     // Show centimetres as the unit.
}                                                      // End the running display.

void displayFinalResult() {                            // Display the recorded result after reaching BBB.
  clearLCDRow(0);                                      // Clear the first row.
  lcd.print("FIN T:");                                 // Mark the finish and label the time.
  lcd.print(finalTime / 1000);                         // Show the whole seconds at the finish.
  lcd.print('.');                                      // Add the decimal point.
  lcd.print((finalTime % 1000) / 100);                 // Show the tenths digit.
  lcd.print("s");                                      // Label the time in seconds.

  clearLCDRow(1);                                      // Clear the distance row.
  lcd.print("Dist:");                                  // Label the final distance.
  lcd.print(finalDistance, 1);                         // Show the final distance to one decimal place.
  lcd.print("cm");                                     // Label the result in centimetres.
}                                                      // End the final display.

// One timed stop per run
bool holdTimedStop(unsigned long now) {                // Return true while the scheduled stop must prevent movement.
  if (timedStopState == BeforeTimedStop && calculateDistance() >= timedStopDistanceCm) { // Trigger this stop once, on reaching the 300 cm estimate.
    driveMotors(0, 0);                                 // Stop both motors at the 300 cm target.
    timedStopStartedAt = millis();                     // Record the actual start of the three-second wait.
    timedStopState = WaitingAtTimedStop;               // Remember that the robot is waiting.
    lastDisplayUpdate = now - displayInterval;         // Make the next LCD update due immediately.
    return true;                                       // Skip steering for this pass.
  }                                                    // End the start of the timed stop.

  if (timedStopState == WaitingAtTimedStop) {          // Check whether the robot is still waiting.
    if (now - timedStopStartedAt < timedStopDurationMs) return true; // Keep the motors stopped until 3000 ms have passed.
    timedStopState = AfterTimedStop;                   // Prevent another timed stop in the same run.
    lastDisplayUpdate = now - displayInterval;         // Request a prompt LCD refresh after the pause.
  }                                                    // End the waiting state.
  return false;                                        // Allow the line sensors to control the motors.
}                                                      // End the timed stop routine.

void startLineFollowing() {                            // Begin a new run after a valid SELECT press.
  timedStopState = BeforeTimedStop;                    // Enable the 300 cm stop for this run.
  recoveryState = Following;                           // Reset the steering mode.

  noInterrupts();                                      // Pause encoder interrupts while zeroing both counters.
  leftPulses = 0;                                      // Set the left distance origin here.
  rightPulses = 0;                                     // Set the right distance origin here.
  interrupts();                                        // Resume counting from this point.

  startTime = millis();                                // Start timing at SELECT. There is no ramp detector.
  finalTime = 0;                                       // Clear the previous finishing time.
  finalDistance = 0.0;                                 // Clear the previous finishing distance.
  isRunning = true;                                    // Enable line following.
  lastDisplayUpdate = startTime - displayInterval;     // Make the first display update due.
  lcd.clear();                                         // Clear the previous message.
}                                                      // End the run initialisation.

// Hardware setup
void setup() {                                         // Configure the hardware once after reset.
  lcd.begin(16, 2);                                    // Initialise 16 columns and two rows.
  pinMode(IN1, OUTPUT);                                // Configure right forward control as an output.
  pinMode(IN2, OUTPUT);                                // Configure right reverse control as an output.
  pinMode(IN3, OUTPUT);                                // Configure left reverse control as an output.
  pinMode(IN4, OUTPUT);                                // Configure left forward control as an output.

  pinMode(LEFT_ENCODER, INPUT_PULLUP);                 // Enable the internal pull-up on D2.
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);                // Enable the internal pull-up on D3.

  pinMode(LEFT_IR, INPUT);                             // Read the left line sensor.
  pinMode(MIDDLE_IR, INPUT);                           // Read the middle line sensor.
  pinMode(RIGHT_IR, INPUT);                            // Read the right line sensor.

  digitalWrite(IN1, LOW);                              // Start with IN1 off.
  digitalWrite(IN2, LOW);                              // Start with IN2 off.
  digitalWrite(IN3, LOW);                              // Start with IN3 off.
  digitalWrite(IN4, LOW);                              // Start with IN4 off.

  noInterrupts();                                      // Pause interrupts during encoder setup.
  EICRA |= _BV(ISC01) | _BV(ISC00);                    // Count rising edges on external interrupt 0.
  EICRA |= _BV(ISC11) | _BV(ISC10);                    // Count rising edges on external interrupt 1.
  EIFR = _BV(INTF0) | _BV(INTF1);                      // Clear any pending encoder interrupts.
  EIMSK |= _BV(INT0) | _BV(INT1);                      // Enable both encoder interrupts.
  interrupts();                                        // Resume interrupts.

  lcd.setCursor(0, 0);                                 // Select the first LCD row.
  lcd.print("Press SELECT");                           // Show the button to press.
  lcd.setCursor(0, 1);                                 // Select the second LCD row.
  lcd.print("to start");                               // Complete the startup instruction.
}                                                      // End the hardware setup.

// Main program
void loop() {                                          // Repeat keypad, sensor, motor and LCD processing.
  unsigned long now = millis();                        // Take a time reading for this pass.
  int keypadValue = analogRead(keypadPin);             // Read the keypad voltage through A0.
  bool selectReading = keypadValue >= selectMin && keypadValue < selectMax; // Treat 600 through 799 as SELECT.

  if (selectReading != lastSelectReading) {            // Detect a change in the raw button reading.
    lastSelectChange = now;                            // Restart the 50 ms debounce timer.
    lastSelectReading = selectReading;                 // Remember the latest reading.
  }                                                    // End the raw keypad check.

  if (now - lastSelectChange >= debounceInterval && selectReading != selectPressed) { // Accept only a new state that has remained stable for 50 ms.
    selectPressed = selectReading;                     // Store the accepted state.
    if (selectPressed && !isRunning) {                 // Start on a new press only if the robot is idle.
      startLineFollowing();                            // Reset the counts, clock and steering for this run.
    }                                                  // End the start request.
  }                                                    // End the debounced input check.

  if (isRunning) {                                     // Perform steering and distance checks only during a run.
    const unsigned long recoveryForwardMs = 100;       // Drive straight for 100 ms after finding the line again.
    static unsigned long recoveryForwardStart = 0;     // Remember when that short straight section began.

    bool leftBlack = digitalRead(LEFT_IR) == LEFT_BLACK; // Convert the left LOW signal into a black detection.
    bool middleBlack = digitalRead(MIDDLE_IR) == MIDDLE_BLACK; // Convert the middle HIGH signal into a black detection.
    bool rightBlack = digitalRead(RIGHT_IR) == RIGHT_BLACK; // Convert the right LOW signal into a black detection.

    if (!holdTimedStop(now)) {                         // Follow the line unless the three-second stop is active.
      if (recoveryState == MovingForward && now - recoveryForwardStart >= recoveryForwardMs) { // Check whether the 100 ms straight run has elapsed.
        recoveryState = Following;                     // Resume normal steering.
      }                                                // End the recovery time check.
      if (recoveryState == SearchingClockwise && (leftBlack || middleBlack || rightBlack)) { // Check whether any sensor has found black during the search.
        recoveryForwardStart = now;                    // Record the instant the line was found.
        recoveryState = MovingForward;                 // Request a short forward movement.
      }                                                // End the line detection check.

      if (leftBlack && middleBlack && rightBlack) {    // Give BBB priority as the finish marker.
        driveMotors(0, 0);                             // Stop both sides at the finish.
        finalTime = millis() - startTime;              // Save elapsed time including any pauses.
        finalDistance = calculateDistance();           // Store the average wheel travel.
        isRunning = false;                             // End this run and wait for another SELECT press.
        recoveryState = Following;                     // Clear the recovery mode.
        displayFinalResult();                          // Print the final time and distance.
      }                                                // End the finish handling.
      else if (recoveryState == MovingForward) {       // After finding the line, go straight unless BBB was detected.
        driveMotors(1, 1);                             // Drive both sides forward.
      }                                                // End the short forward movement.
      else if (leftBlack && rightBlack) {              // Both outer sensors see black. BBB was checked first.
        driveMotors(0, 0);                             // Stop for BWB but keep the run active.
      }                                                // End the temporary stop.
      else if (leftBlack) {                            // BWW or BBW requires a left correction.
        driveMotors(-1, 1);                            // Reverse the left side and drive the right side forward.
      }                                                // End the left correction.
      else if (rightBlack) {                           // WWB or WBB requires a right correction.
        driveMotors(1, -1);                            // Drive the left side forward and reverse the right side.
      }                                                // End the right correction.
      else if (middleBlack) {                          // Only the centre sensor sees black, giving WBW.
        driveMotors(1, 1);                             // Follow the line straight ahead.
      }                                                // End the straight movement.
      else {                                           // No sensor sees black, giving WWW.
        recoveryState = SearchingClockwise;            // Enter the clockwise search mode.
        driveMotors(1, -1);                            // Pivot right until the line is found.
      }                                                // End the clockwise search command.
    }                                                  // End the steering decision.

    if (isRunning && millis() - lastDisplayUpdate >= displayInterval) { // Refresh the running screen every 100 ms while active.
      lastDisplayUpdate = millis();                    // Remember the most recent refresh time.
      displayRunning(leftBlack, middleBlack, rightBlack); // Send the three sensor readings to the display routine.
    }                                                  // End the LCD refresh.
  }                                                    // End the active run processing.
}                                                      // End the main loop pass.
