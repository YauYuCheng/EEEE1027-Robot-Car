#include <LiquidCrystal.h>  // Include the library used to control the LCD screen.
#include <avr/interrupt.h> // Include the library used to handle hardware interrupts.

// ========================================
// LCD KEYPAD SHIELD
// ========================================

// Assign the Arduino pins connected to the LCD.
// Pin order: RS, Enable, DB4, DB5, DB6, DB7.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// All five buttons on the LCD Keypad Shield use analogue pin A0.
const byte keypadPin = A0;

// Minimum analogue reading for detecting the SELECT button.
const int selectMin = 600;

// Upper limit of the analogue reading for the SELECT button.
const int selectMax = 800;

// The button signal must remain stable for 50 ms.
// This prevents accidental multiple button detections.
const unsigned long debounceInterval = 50;

// ========================================
// L298N MOTOR CONNECTIONS
// ========================================

// Right-hand side motors.

// Connect IN1 of the L298N to Arduino pin A1.
#define IN1 A1

// Connect IN2 of the L298N to Arduino pin A2.
#define IN2 A2

// Left-hand side motors.

// Connect IN3 of the L298N to Arduino pin A3.
#define IN3 A3

// Connect IN4 of the L298N to Arduino pin A4.
#define IN4 A4

// ========================================
// WHEEL ENCODERS
// ========================================

// Connect the left encoder output to digital pin D2.
#define LEFT_ENCODER 2

// Connect the right encoder output to digital pin D3.
#define RIGHT_ENCODER 3

// Store the number of pulses detected by the left encoder.
// "volatile" tells the compiler that this value may change
// unexpectedly because it is updated by an interrupt.
// "unsigned long" stores large non-negative whole numbers.
volatile unsigned long leftPulses = 0;

// Store the number of pulses detected by the right encoder.
volatile unsigned long rightPulses = 0;

// ========================================
// IR SENSOR CONNECTIONS
// ========================================

// Connect the left Veroboard IR sensor to D12.
#define LEFT_IR 12

// Connect the middle commercial IR sensor to D13.
#define MIDDLE_IR 13

// Connect the right Veroboard IR sensor to D11.
#define RIGHT_IR 11

// The left Veroboard sensor produces LOW when detecting black.
#define LEFT_BLACK LOW

// The middle commercial sensor produces HIGH when detecting black.
#define MIDDLE_BLACK HIGH

// The right Veroboard sensor produces LOW when detecting black.
#define RIGHT_BLACK LOW

// ========================================
// DISTANCE CALIBRATION
// ========================================

// Set the diameter of the robot vehicle's wheels to 7 cm.
// "float" allows numbers containing decimal places.
const float wheelDiameterCm = 7.0;

// Set the calibrated pulses per revolution (PPR)
// based on the testing of a 650 cm route.

// Calibrated PPR value for the left encoder.
const float leftPPR = 74.29;

// Calibrated PPR value for the right encoder.
const float rightPPR = 74.29;

// ========================================
// TIMER AND LCD
// ========================================

// Update the LCD once every 100 milliseconds.
const unsigned long displayInterval = 100;

// Store the time when the robot starts moving.
unsigned long startTime = 0;

// Store the total time taken to complete the route.
unsigned long finalTime = 0;

// Store the time of the previous LCD update.
unsigned long lastDisplayUpdate = 0;

// Store the final calculated distance travelled in cm.
float finalDistance = 0.0;

// Indicate whether the robot is currently running.
// false = not running.
// true = running.
bool isRunning = false;

// Store the previous raw reading of the SELECT button.
bool lastSelectReading = false;

// Store the confirmed state of the SELECT button.
bool selectPressed = false;

// Store the time when the SELECT button reading last changed.
unsigned long lastSelectChange = 0;

// ========================================
// MOTOR CONTROL
// ========================================

// Motor direction values:
//  1 = Forward
// -1 = Reverse
//  0 = Stop

// Create a function to control the left and right motors.
// The function receives two integer direction values.
void driveMotors(int leftDirection,
                 int rightDirection) {

  // Store the previous direction of the left motors.
  // "static" allows the value to be retained
  // even after the function has finished running.
  static int previousLeft = 0;

  // Store the previous direction of the right motors.
  static int previousRight = 0;

  // Check whether both requested motor directions
  // are the same as the previous motor directions.
  if (leftDirection == previousLeft &&
      rightDirection == previousRight) {

    // Exit the function without changing anything.
    // This avoids repeatedly sending the same motor signals.
    return;
  }

  // Stop both sides of the vehicle before changing direction.
  // Setting both inputs of each H-bridge channel LOW
  // stops the driving action of the motors.
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // Check whether either side was previously moving.
  // || means OR.
  // != means NOT EQUAL TO.
  if (previousLeft != 0 ||
      previousRight != 0) {

    // Wait for 5 milliseconds before changing direction.
    // This provides a brief transition between motor commands.
    delay(5);
  }

  // RIGHT MOTOR

  // If rightDirection is positive, set IN1 HIGH.
  // Otherwise, set IN1 LOW.
  digitalWrite(
    IN1,
    rightDirection > 0 ? HIGH : LOW
  );

  // If rightDirection is negative, set IN2 HIGH.
  // Otherwise, set IN2 LOW.
  digitalWrite(
    IN2,
    rightDirection < 0 ? HIGH : LOW
  );

  // LEFT MOTOR

  // If leftDirection is negative, set IN3 HIGH.
  // Otherwise, set IN3 LOW.
  digitalWrite(
    IN3,
    leftDirection < 0 ? HIGH : LOW
  );

  // If leftDirection is positive, set IN4 HIGH.
  // Otherwise, set IN4 LOW.
  // The left and right motor signal arrangements differ
  // according to the motor wiring and orientation.
  digitalWrite(
    IN4,
    leftDirection > 0 ? HIGH : LOW
  );

  // Save the latest left motor direction.
  previousLeft = leftDirection;

  // Save the latest right motor direction.
  previousRight = rightDirection;
}

// ========================================
// ENCODER INTERRUPTS
// ========================================

// ISR stands for Interrupt Service Routine.
// INT0 is the external interrupt associated with D2
// on the Arduino Uno.
ISR(INT0_vect) {

  // Increase the left encoder pulse count by 1
  // whenever a rising-edge interrupt occurs on D2.
  leftPulses++;
}

// INT1 is the external interrupt associated with D3
// on the Arduino Uno.
ISR(INT1_vect) {

  // Increase the right encoder pulse count by 1
  // whenever a rising-edge interrupt occurs on D3.
  rightPulses++;
}

// ========================================
// DISTANCE CALCULATION
// ========================================

// Create a function to calculate the distance travelled.
// "float" means the function returns a decimal number.
float calculateDistance() {

  // Create a temporary variable for the left pulse count.
  unsigned long leftCount;

  // Create a temporary variable for the right pulse count.
  unsigned long rightCount;

  // Temporarily disable interrupts to prevent the encoder
  // counters from changing while they are being copied.
  noInterrupts();

  // Copy the current left encoder pulse count.
  leftCount = leftPulses;

  // Copy the current right encoder pulse count.
  rightCount = rightPulses;

  // Re-enable interrupts after copying both pulse counts.
  interrupts();

  // Calculate the wheel circumference using C = pi x D.
  // This represents the distance travelled per wheel revolution.
  float wheelCircumference =
    3.14159 * wheelDiameterCm;

  // Calculate the distance travelled by the left wheel.
  // Distance = Number of pulses x circumference / PPR.
  float leftDistance =
    leftCount * wheelCircumference / leftPPR;

  // Calculate the distance travelled by the right wheel.
  float rightDistance =
    rightCount * wheelCircumference / rightPPR;

  // Calculate and return the average of the two distances.
  return (leftDistance + rightDistance) / 2.0;
}

// ========================================
// LCD HELPER
// ========================================

// Create a function to clear one row of the LCD.
// The function receives the row number as an argument.
// Row 0 = First row.
// Row 1 = Second row.
void clearLCDRow(byte row) {

  // Move the LCD cursor to the first column of the selected row.
  lcd.setCursor(0, row);

  // Print 16 blank spaces to erase the existing characters.
  lcd.print("                ");

  // Return the cursor to the beginning of the selected row.
  lcd.setCursor(0, row);
}

// ========================================
// LIVE LCD DISPLAY
// ========================================

// Create a function to display the current sensor pattern,
// elapsed time and calculated distance while the robot runs.
void displayRunning(
  bool leftBlack,    // Whether the left sensor detects black.
  bool middleBlack,  // Whether the middle sensor detects black.
  bool rightBlack    // Whether the right sensor detects black.
) {

  // Calculate the time elapsed since the robot started.
  // millis() returns the time since Arduino was powered on
  // or reset, measured in milliseconds.
  unsigned long elapsedTime =
    millis() - startTime;

  // Call the distance calculation function
  // and store the calculated distance.
  float distance =
    calculateDistance();

  // FIRST ROW: IR PATTERN AND TIME

  // Clear the first row of the LCD.
  clearLCDRow(0);

  // Display B if the left sensor detects black.
  // Otherwise, display W for white.
  lcd.print(leftBlack ? 'B' : 'W');

  // Display the middle sensor's detection result.
  lcd.print(middleBlack ? 'B' : 'W');

  // Display the right sensor's detection result.
  lcd.print(rightBlack ? 'B' : 'W');

  // Print a space followed by T: to represent time.
  lcd.print(" T:");

  // Convert milliseconds into whole seconds
  // using integer division.
  lcd.print(elapsedTime / 1000);

  // Print the decimal point.
  lcd.print('.');

  // Obtain the remaining milliseconds using modulo (%).
  // Divide by 100 to display one decimal place of a second.
  lcd.print(
    (elapsedTime % 1000) / 100
  );

  // Print s to indicate seconds.
  lcd.print("s");

  // SECOND ROW: DISTANCE

  // Clear the second row of the LCD.
  clearLCDRow(1);

  // Print Dist: to represent distance.
  lcd.print("Dist:");

  // Display the calculated distance to one decimal place.
  lcd.print(distance, 1);

  // Print cm to indicate centimetres.
  lcd.print("cm");
}

// ========================================
// FINAL LCD DISPLAY
// ========================================

// Create a function to display the final time and distance
// after the robot reaches the finishing point.
void displayFinalResult() {

  // FIRST ROW: FINAL TIME

  // Clear the first row of the LCD.
  clearLCDRow(0);

  // Print FIN T: to indicate the final elapsed time.
  lcd.print("FIN T:");

  // Convert the final time from milliseconds to whole seconds.
  lcd.print(finalTime / 1000);

  // Print the decimal point.
  lcd.print('.');

  // Calculate and display the first decimal place.
  lcd.print(
    (finalTime % 1000) / 100
  );

  // Print the unit of time.
  lcd.print("s");

  // SECOND ROW: FINAL DISTANCE

  // Clear the second row of the LCD.
  clearLCDRow(1);

  // Print the distance label.
  lcd.print("Dist:");

  // Display the final distance to one decimal place.
  lcd.print(finalDistance, 1);

  // Print the unit of distance.
  lcd.print("cm");
}

// ========================================
// SETUP
// ========================================

// The setup function runs once when the Arduino
// is powered on or reset.
void setup() {

  // Initialise the LCD with 16 columns and 2 rows.
  lcd.begin(16, 2);

  // MOTOR PINS

  // Configure all four motor control pins as outputs
  // so that the Arduino can send signals to the L298N.
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // ENCODER PINS

  // Configure the left encoder pin as an input
  // with the Arduino's internal pull-up resistor enabled.
  pinMode(LEFT_ENCODER, INPUT_PULLUP);

  // Configure the right encoder pin as an input
  // with the internal pull-up resistor enabled.
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  // IR SENSOR PINS

  // Configure the left IR sensor pin as an input
  // to receive its digital output signal.
  pinMode(LEFT_IR, INPUT);

  // Configure the middle IR sensor pin as an input.
  pinMode(MIDDLE_IR, INPUT);

  // Configure the right IR sensor pin as an input.
  pinMode(RIGHT_IR, INPUT);

  // Set all four motor control pins LOW initially
  // to prevent the robot from moving before SELECT is pressed.
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // CONFIGURE ENCODER INTERRUPTS

  // Temporarily disable interrupts while configuring
  // the hardware interrupt registers.
  noInterrupts();

  // Configure INT0 (D2) to detect rising edges.
  // A rising edge occurs when the signal changes from LOW to HIGH.
  // EICRA is the External Interrupt Control Register A.
  // _BV() creates a bit mask for a particular register bit.
  // |= sets the selected bits without changing the other bits.
  EICRA |= _BV(ISC01) | _BV(ISC00);

  // Configure INT1 (D3) to detect rising edges.
  EICRA |= _BV(ISC11) | _BV(ISC10);

  // Clear any pending interrupt flags for INT0 and INT1.
  // EIFR is the External Interrupt Flag Register.
  // Writing 1 to these flag bits clears them.
  EIFR = _BV(INTF0) | _BV(INTF1);

  // Enable both external interrupts.
  // EIMSK is the External Interrupt Mask Register.
  EIMSK |= _BV(INT0) | _BV(INT1);

  // Re-enable interrupts after configuration.
  interrupts();

  // Move the LCD cursor to the first column of the first row.
  lcd.setCursor(0, 0);

  // Ask the user to press the SELECT button.
  lcd.print("Press SELECT");

  // Move the cursor to the first column of the second row.
  lcd.setCursor(0, 1);

  // Complete the starting instruction.
  lcd.print("to start");
}

// ========================================
// MAIN LOOP
// ========================================

// The loop function runs repeatedly while Arduino is powered on.
void loop() {

  // Store the current time in milliseconds.
  unsigned long now = millis();

  // ====================================
  // SELECT BUTTON
  // ====================================

  // Read the analogue voltage from the LCD keypad.
  // Arduino converts the voltage into a value from 0 to 1023.
  int keypadValue =
    analogRead(keypadPin);

  // Check whether the reading is within the SELECT button range.
  // The result is true when the value is from 600 to 799.
  // && means both conditions must be true.
  bool selectReading =
    keypadValue >= selectMin &&
    keypadValue < selectMax;

  // Check whether the current button reading differs
  // from the previous button reading.
  if (selectReading != lastSelectReading) {

    // Record the time when the button reading changed.
    lastSelectChange = now;

    // Update the previous reading with the latest reading.
    lastSelectReading = selectReading;
  }

  // Check whether the reading has remained stable for 50 ms
  // and differs from the previously confirmed button state.
  if (
    now - lastSelectChange >= debounceInterval &&
    selectReading != selectPressed
  ) {

    // Update the confirmed button state.
    selectPressed = selectReading;

    // Start the robot only when SELECT is pressed
    // and the robot is not already running.
    // ! means NOT, so !isRunning means the robot is not running.
    if (selectPressed && !isRunning) {

      // RESET ENCODER COUNTERS

      // Disable interrupts temporarily to safely reset the counters.
      noInterrupts();

      // Reset the left encoder pulse count to zero.
      leftPulses = 0;

      // Reset the right encoder pulse count to zero.
      rightPulses = 0;

      // Re-enable interrupts after resetting both counters.
      interrupts();

      // RESET TIMER

      // Record the current time as the starting time.
      startTime = millis();

      // Reset the previous final time.
      finalTime = 0;

      // RESET DISTANCE

      // Reset the previous final distance.
      finalDistance = 0.0;

      // START ROBOT

      // Set the running status to true.
      // This allows the line-following section to operate.
      isRunning = true;

      // Set the previous LCD update time to 100 ms earlier.
      // This allows the LCD to update immediately.
      lastDisplayUpdate =
        startTime - displayInterval;

      // Clear the entire LCD screen.
      lcd.clear();
    }
  }

  // ====================================
  // LINE FOLLOWING
  // ====================================

  // Execute the line-following program only
  // when the robot is in the running state.
  if (isRunning) {

    // Read the left IR sensor and compare its signal
    // with LEFT_BLACK, which is LOW.
    // Store true if the sensor detects black.
    bool leftBlack =
      digitalRead(LEFT_IR) == LEFT_BLACK;

    // Read the middle IR sensor and compare its signal
    // with MIDDLE_BLACK, which is HIGH.
    bool middleBlack =
      digitalRead(MIDDLE_IR) == MIDDLE_BLACK;

    // Read the right IR sensor and compare its signal
    // with RIGHT_BLACK, which is LOW.
    bool rightBlack =
      digitalRead(RIGHT_IR) == RIGHT_BLACK;

    // ==================================
    // BBB = FINISH
    // ==================================

    // Check whether all three sensors detect black.
    // This represents the finishing line.
    if (
      leftBlack &&
      middleBlack &&
      rightBlack
    ) {

      // Stop both the left and right motors.
      driveMotors(0, 0);

      // Calculate the total time taken to complete the route.
      finalTime = millis() - startTime;

      // Calculate and store the final distance travelled.
      finalDistance = calculateDistance();

      // Change the running status to false
      // to terminate the line-following operation.
      isRunning = false;

      // Display the final time and distance on the LCD.
      displayFinalResult();
    }

    // ==================================
    // BWB = STOP
    // ==================================

    // Check whether both outer sensors detect black.
    // Since BBB has already been checked, this means BWB.
    else if (
      leftBlack &&
      rightBlack
    ) {

      // Stop both motors.
      // The robot remains in the running state.
      driveMotors(0, 0);
    }

    // ==================================
    // LEFT SENSOR BLACK
    // ==================================

    // Check whether the left sensor detects black.
    // This includes the BBW and BWW conditions.
    else if (leftBlack) {

      // Rotate the robot towards the left.
      // Left motors reverse; right motors move forward.
      driveMotors(-1, 1);
    }

    // ==================================
    // RIGHT SENSOR BLACK
    // ==================================

    // Check whether the right sensor detects black.
    // This includes the WBB and WWB conditions.
    else if (rightBlack) {

      // Rotate the robot towards the right.
      // Left motors move forward; right motors reverse.
      driveMotors(1, -1);
    }

    // ==================================
    // MIDDLE SENSOR BLACK
    // ==================================

    // Check whether the middle sensor detects black.
    // Since the outer sensors have already been checked,
    // this represents the WBW condition.
    else if (middleBlack) {

      // Move the robot forward.
      // Both sides of the motors rotate forward.
      driveMotors(1, 1);
    }

    // ==================================
    // WWW = STOP, NO ROTATION
    // ==================================

    // Execute this section if none of the previous
    // sensor conditions are true.
    else {

      // All three sensors detect white.
      // Stop the motors to prevent the robot
      // from continuing away from the track.
      driveMotors(0, 0);
    }

    // ==================================
    // UPDATE LCD EVERY 100 ms
    // ==================================

    // Check whether the robot is still running
    // and at least 100 ms has passed since the last LCD update.
    if (
      isRunning &&
      millis() - lastDisplayUpdate >=
      displayInterval
    ) {

      // Record the current time as the latest LCD update time.
      lastDisplayUpdate = millis();

      // Call the function to display the current sensor pattern,
      // elapsed time and calculated distance.
      displayRunning(
        leftBlack,
        middleBlack,
        rightBlack
      );
    }
  }
}
