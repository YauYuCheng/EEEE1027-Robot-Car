#include <LiquidCrystal.h>                             // Load the library for the LCD keypad shield.
#include <math.h>                                      // Provide maths functions for angles and vector lengths.
#include <avr/interrupt.h>                             // Enable the Uno's timer interrupt routines.

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);                   // Connect LCD pins RS, E and DB4 to DB7 to D8, D9 and D4 to D7.

const byte keypadPin = A0;                             // Read the keypad voltage on analogue pin A0.
const byte IN1 = A1;                                   // Use A1 for the right motor's forward input.
const byte IN2 = A2;                                   // Use A2 for the right motor's reverse input.
const byte IN3 = A3;                                   // Use A3 for the left motor's reverse input.
const byte IN4 = A4;                                   // Use A4 for the left motor's forward input.

const byte mpuSdaPin = 11;                             // Use D11 for the MPU-6050 data line (SDA).
const byte mpuSclPin = 12;                             // Use D12 for the MPU-6050 clock line (SCL).
const unsigned int i2cHalfPeriodUs = 5;                // Wait 5 microseconds for each half of a clock cycle.
const unsigned long i2cClockTimeoutUs = 2000;          // Allow up to 2 ms for the clock line to rise.

const float rampEnterDeg = 6.0f;                       // Treat a tilt of 6 degrees or more as a possible ramp.
const float flatPitchDeg = 5.0f;                       // Treat a tilt of 5 degrees or less as level after climbing.
const unsigned long rampConfirmMs = 80;                // Require the ramp tilt to last at least 80 ms.
const unsigned long crestSettleMs = 4000;              // Wait 4 seconds at the top before turning.
const unsigned long turnSettleMs = 150;                // Measure any extra rotation for 150 ms after stopping.
const unsigned long climbTimeoutMs = 20000;            // Allow 20 seconds in total to approach and climb the ramp.
const unsigned long turnTimeoutMs = 8000;              // Allow up to 8 seconds for the powered turn.
const float turnTargetDeg = 360.0f;                    // Aim for one complete clockwise rotation.
// The last run settled at 380 degrees; command the stop 20 degrees earlier.
const float turnBrakeLeadDeg = 20.0f;                  // Stop driving at 340 degrees to allow for overshoot.

const unsigned long sampleIntervalUs = 10000;          // Aim to read the sensor every 10 ms.
const unsigned long maxSampleGapUs = 100000;           // Stop if more than 100 ms elapses between samples.
const unsigned long displayIntervalMs = 100;           // Refresh the LCD every 100 ms.
const float gyroLsbPerDegPerSec = 32.8f;               // At +/-1000 deg/s, 32.8 raw counts represent 1 deg/s.
const float degreesPerRadian = 57.2957795f;            // Multiply radians by this value to obtain degrees.
const float tiltFilterTauSeconds = 0.35f;              // Set how quickly the accelerometer corrects gyro drift.

enum Phase { Ready, Driving, OnRamp, CrestStop, Turning, TurnSettling, Finished, Fault };  // List the possible stages of a run.
Phase phase = Ready;                                   // Wait for SELECT at power-up.
unsigned long phaseStartedAt = 0;                      // Store when the current stage began, in milliseconds.
unsigned long driveStartedAt = 0;                      // Time the approach and climb from the start of motion.
unsigned long conditionSince = 0;                      // Track how long a condition has stayed true.
unsigned long lastSampleUs = 0;                        // Remember the previous sample time in microseconds.
unsigned long lastDisplayAt = 0;                       // Remember the previous LCD update time in milliseconds.

byte mpuAddress = 0x68;                                // Try the sensor's lower I2C address first.
struct Vector3 {                                       // Group three measurements into one vector.
  float x;                                             // Store the component along the X axis.
  float y;                                             // Store the component along the Y axis.
  float z;                                             // Store the component along the Z axis.
};                                                     // Complete the three-axis data type.

struct Motion {                                        // Group the readings from one sensor sample.
  Vector3 acceleration;                                // Store acceleration on all three axes in g.
  Vector3 gyroRate;                                    // Store rotation rates in degrees per second.
};                                                     // Complete the motion sample data type.

Vector3 levelGravity = {0.0f, 0.0f, 1.0f};             // Use the Z axis as the level reference until calibration.
Vector3 estimatedGravity = {0.0f, 0.0f, 1.0f};         // Start with the same estimate of the gravity direction.
Vector3 gyroBias = {0.0f, 0.0f, 0.0f};                 // Assume zero gyro offset until calibration.
float tiltDeg = 0.0f;                                  // Track tilt relative to the starting floor.
float peakRampDeg = 0.0f;                              // Remember the largest tilt measured on the ramp.
float turnDegrees = 0.0f;                              // Accumulate the signed angle during the turn.
float previousYawRate = 0.0f;                          // Keep the last rotation rate for averaging.

bool readMotion(Motion &motion);                       // Declare the function that reads a motion sample.
void correctForwardHeading(const Motion &motion, float dt);  // Declare the steering correction using elapsed time dt.
float vectorLength(const Vector3 &vector);             // Declare the function that finds a vector's magnitude.
void updateTilt(const Motion &motion, float dt);       // Declare the function that estimates the current tilt.

// Starting right-wheel power when driving forward. The gyro trims it while driving.
const byte rightForwardPowerPercent = 80;              // Start the right motor at 80% duty when driving forward.
const byte rightTurnPowerPercent = 85;                 // Use 85% duty when reversing the right motor to turn.
const byte minForwardPowerPercent = 50;                // Keep the forward duty cycle at or above 50%.
const byte maxForwardPowerPercent = 98;                // Limit the forward duty cycle to 98%.
static_assert(rightForwardPowerPercent >= minForwardPowerPercent &&  // Check the lower limit at compile time.
              rightForwardPowerPercent <= maxForwardPowerPercent,  // Check the upper limit as well.
              "Forward power is outside the steering range");  // Show this error if the starting duty is out of range.
static_assert(rightTurnPowerPercent >= 1 && rightTurnPowerPercent <= 100,  // Check that the turning duty is between 1% and 100%.
              "Turn power must be 1 to 100 percent");  // Show this error if the turning duty is invalid.
float forwardHeadingErrorDeg = 0.0f;                   // Start with no deviation from the intended heading.
const byte rightMotorPortMask = _BV(PC1) | _BV(PC2);   // Select the two right motor inputs on Uno pins A1 and A2.
const byte rightPwmInterrupts = _BV(OCIE2A) | _BV(OCIE2B);  // Select both Timer2 compare interrupts.
const unsigned int rightPwmPeriodTicks = F_CPU / 64UL / 1000UL;  // Calculate the timer ticks per 1 ms cycle.
volatile byte rightMotorDriveBits = 0;                 // Share the active motor pin with the interrupt routine.

ISR(TIMER2_COMPA_vect) {                               // Run at the start of each new motor pulse.
  PORTC = (PORTC & ~rightMotorPortMask) | rightMotorDriveBits;  // Set the chosen direction pin and preserve unrelated pins.
}                                                      // End the pulse-start routine.

ISR(TIMER2_COMPB_vect) {                               // Run when the active part of the pulse ends.
  PORTC &= ~rightMotorPortMask;                        // Set both right motor inputs low for the rest of the cycle.
}                                                      // End the pulse-stop routine.

void setRightPwmPercent(byte percent) {                // Set the right motor's percentage of on-time.
  OCR2B = rightPwmPeriodTicks * percent / 100 - 1;     // Convert the percentage to a timer count starting at zero.
}                                                      // Finish setting the pulse width.

void correctForwardHeading(const Motion &motion, float dt) {  // Adjust the right wheel to keep the robot moving straight.
  // Project the gyro onto the chassis-up axis measured on the starting floor.
  // Positive yaw is a left turn, so reduce right-wheel power to steer back.
  const float yawRate = (motion.gyroRate.x - gyroBias.x) * levelGravity.x  // Remove the X offset and take the vertical component.
                      + (motion.gyroRate.y - gyroBias.y) * levelGravity.y  // Add the corrected Y contribution.
                      + (motion.gyroRate.z - gyroBias.z) * levelGravity.z;  // Add the Z contribution to get the turning rate in deg/s.
  forwardHeadingErrorDeg += yawRate * dt;              // Convert the rate to an angle and add it to the heading error.
  const float power = rightForwardPowerPercent - 1.5f * forwardHeadingErrorDeg  // Correct the motor duty according to the heading error.
                                               - 0.2f * yawRate;  // Also compensate for how quickly the robot is turning.
  const float bounded = fminf(maxForwardPowerPercent, fmaxf(minForwardPowerPercent, power));  // Keep the requested duty between 50% and 98%.
  setRightPwmPercent((byte)(bounded + 0.5f));          // Round to a whole percentage and update the pulse width.
}                                                      // Finish correcting the heading.

void configureRightMotorPwm() {                        // Prepare Timer2 to control the right motor speed.
  TCCR2B = 0;                                          // Stop Timer2 while changing its settings.
  TIMSK2 &= ~rightPwmInterrupts;                       // Disable both motor interrupts during setup.
  TCCR2A = _BV(WGM21);                                 // Reset the timer counter when it reaches compare value A.
  OCR2A = rightPwmPeriodTicks - 1;                     // Set the last count in each 1 ms cycle.
  setRightPwmPercent(rightForwardPowerPercent);        // Set the initial pulse width for driving forward.
  TCCR2B = _BV(CS22);                                  // Start Timer2 at the CPU clock divided by 64.
}                                                      // Finish configuring Timer2.

// The left motor stays at full power. The right direction inputs are pulsed
// while moving, so the L298N wiring and ENA/ENB jumpers stay in place.
void driveMotors(int left, int right) {                // Use 1 for forward, -1 for reverse and 0 for stop.
  static int previousLeft = 0;                         // Remember the previous left wheel command across calls.
  static int previousRight = 0;                        // Remember the previous right wheel command across calls.

  if (left == previousLeft && right == previousRight) return;  // Leave the motors running if neither command changed.

  TIMSK2 &= ~rightPwmInterrupts;                       // Disable right motor pulses before switching direction.
  digitalWrite(IN1, LOW);                              // Turn off the right forward input.
  digitalWrite(IN2, LOW);                              // Turn off the right reverse input.
  digitalWrite(IN3, LOW);                              // Turn off the left reverse input.
  digitalWrite(IN4, LOW);                              // Turn off the left forward input.

  if (previousLeft != 0 || previousRight != 0) delay(5);  // Wait 5 ms if a motor was previously running.

  digitalWrite(IN1, right > 0 ? HIGH : LOW);           // Activate IN1 for right wheel forward motion.
  digitalWrite(IN2, right < 0 ? HIGH : LOW);           // Activate IN2 for right wheel reverse motion.
  digitalWrite(IN3, left < 0 ? HIGH : LOW);            // Activate IN3 for left wheel reverse motion.
  digitalWrite(IN4, left > 0 ? HIGH : LOW);            // Activate IN4 for left wheel forward motion.

  const byte power = right > 0 ? rightForwardPowerPercent : rightTurnPowerPercent;  // Choose the forward or turning duty for the right wheel.
  if (right != 0 && power < 100) {                     // Only pulse the right input for a duty below 100% while moving.
    setRightPwmPercent(power);                         // Apply the duty selected for this direction.
    rightMotorDriveBits = right > 0 ? _BV(PC1) : _BV(PC2);  // Choose A1 for forward pulses or A2 for reverse pulses.
    TCNT2 = 0;                                         // Start counting from zero.
    TIFR2 = _BV(OCF2A) | _BV(OCF2B);                   // Clear both pending compare flags.
    TIMSK2 |= rightPwmInterrupts;                      // Enable interrupts to start and end each pulse.
  }                                                    // Finish setting up the right motor pulses.
  previousLeft = left;                                 // Save the new left wheel command.
  previousRight = right;                               // Save the new right wheel command.
}                                                      // Finish updating both motors.

void clearRow(byte row) {                              // Clear one row of the 16-column display.
  lcd.setCursor(0, row);                               // Move the cursor to the first column of this row.
  lcd.print(F("                "));                    // Overwrite all 16 characters with spaces.
  lcd.setCursor(0, row);                               // Return to the first column for the next message.
}                                                      // Finish clearing the row.

void failAndStop(const __FlashStringHelper *message) {  // Stop the robot and show the reason on the LCD.
  driveMotors(0, 0);                                   // Stop both motors.
  phase = Fault;                                       // Prevent the main loop from restarting the run.
  clearRow(0);                                         // Erase the first LCD row.
  lcd.print(F("Stopped"));                             // Tell the user that motion has stopped.
  clearRow(1);                                         // Erase the second LCD row.
  lcd.print(message);                                  // Show the specific fault message.
}                                                      // Finish handling the fault.

// Software I2C uses open-drain signals. The bus needs external pull-ups
// at the voltage supported by the MPU-6050 breakout.
void i2cRelease(byte pin) {                            // Let go of an I2C line without driving it high.
  pinMode(pin, INPUT);                                 // Use input mode so the pull-up can raise the line.
}                                                      // Finish releasing the line.

void i2cPullLow(byte pin) {                            // Drive an I2C line low.
  pinMode(pin, OUTPUT);                                // Use output mode with the output latch already set low.
}                                                      // Finish pulling the line low.

bool i2cRaiseClock() {                                 // Release the clock and check that it rises.
  i2cRelease(mpuSclPin);                               // Let the SCL pull-up raise the clock line.
  const unsigned long startedAt = micros();            // Start timing the wait in microseconds.

  while (digitalRead(mpuSclPin) == LOW) {              // Wait while the clock is being held low.
    if (micros() - startedAt >= i2cClockTimeoutUs) return false;  // Report failure if SCL stays low for 2 ms.
  }                                                    // Continue once the clock goes high.

  delayMicroseconds(i2cHalfPeriodUs);                  // Hold the high phase for 5 microseconds.
  return true;                                         // Report that the clock rose successfully.
}                                                      // Finish the clock-high phase.

bool i2cStart() {                                      // Begin a new I2C transfer or issue a repeated START.
  i2cRelease(mpuSdaPin);                               // Release the data line before raising the clock.
  delayMicroseconds(i2cHalfPeriodUs);                  // Give the data line time to rise.
  if (!i2cRaiseClock() || digitalRead(mpuSdaPin) == LOW) return false;  // Abort if SCL cannot rise or SDA is still low.

  i2cPullLow(mpuSdaPin);                               // Pull SDA low while SCL is high to signal START.
  delayMicroseconds(i2cHalfPeriodUs);                  // Hold the start condition for 5 microseconds.
  i2cPullLow(mpuSclPin);                               // Lower SCL before sending the first bit.
  delayMicroseconds(i2cHalfPeriodUs);                  // Allow time for the low clock phase.
  return true;                                         // Report a successful START.
}                                                      // Finish generating the start condition.

bool i2cStop() {                                       // End the current I2C transfer.
  i2cPullLow(mpuSclPin);                               // Lower the clock before changing the data line.
  i2cPullLow(mpuSdaPin);                               // Set SDA low in preparation for STOP.
  delayMicroseconds(i2cHalfPeriodUs);                  // Let the two lines settle.
  const bool clockReleased = i2cRaiseClock();          // Try to raise SCL and remember whether it rose.
  i2cRelease(mpuSdaPin);                               // Release SDA while SCL is high to signal STOP.
  delayMicroseconds(i2cHalfPeriodUs);                  // Allow time for SDA to rise.
  return clockReleased && digitalRead(mpuSdaPin) == HIGH;  // Report success only if both lines returned high.
}                                                      // Finish generating the stop condition.

bool i2cWriteBit(bool high) {                          // Send one data bit to the sensor.
  if (high) {                                          // Check whether the bit is 1.
    i2cRelease(mpuSdaPin);                             // Release SDA so the pull-up represents 1.
  } else {                                             // Handle a bit value of 0 instead.
    i2cPullLow(mpuSdaPin);                             // Drive SDA low to represent 0.
  }                                                    // Finish setting the data level.

  delayMicroseconds(i2cHalfPeriodUs);                  // Let SDA settle before the sensor reads it.
  if (!i2cRaiseClock()) return false;                  // Raise SCL for the sensor to read the bit or report failure.
  i2cPullLow(mpuSclPin);                               // Lower SCL to complete this bit.
  return true;                                         // Report that the bit was sent.
}                                                      // Finish sending one bit.

bool i2cReadBit(bool &high) {                          // Read one bit into the caller's variable.
  i2cRelease(mpuSdaPin);                               // Let the sensor control the data line.
  delayMicroseconds(i2cHalfPeriodUs);                  // Give the sensor time to set SDA.
  if (!i2cRaiseClock()) return false;                  // Stop if the clock cannot rise.
  high = digitalRead(mpuSdaPin) == HIGH;               // Store true for a high bit and false for a low bit.
  i2cPullLow(mpuSclPin);                               // Lower SCL to finish the read.
  return true;                                         // Report that the bit was read successfully.
}                                                      // Finish reading one bit.

bool i2cWriteByte(byte value) {                        // Send eight bits and check the sensor's reply.
  for (byte mask = 0x80; mask != 0; mask >>= 1) {      // Select each bit from the most significant to the least.
    if (!i2cWriteBit((value & mask) != 0)) return false;  // Send the selected bit and stop on a clock failure.
  }                                                    // Finish transmitting all eight bits.

  bool nack;                                           // Reserve space for the sensor's acknowledgement bit.
  return i2cReadBit(nack) && !nack;                    // A low reply means the sensor accepted the byte.
}                                                      // Finish sending one byte.

bool i2cReadByte(byte &value, bool acknowledge) {      // Receive eight bits and tell the sensor whether to continue.
  value = 0;                                           // Clear the destination before assembling the byte.
  for (byte bit = 0; bit < 8; bit++) {                 // Read each of the eight bits in order.
    bool high;                                         // Store the next bit here.
    if (!i2cReadBit(high)) return false;               // Abort if the bit cannot be read.
    value = (value << 1) | high;                       // Shift earlier bits left and insert the new bit on the right.
  }                                                    // Finish assembling the byte.

  return i2cWriteBit(!acknowledge);                    // Send a low ACK for more data or a high NACK to finish.
}                                                      // Finish receiving one byte.

bool readRegisters(byte reg, byte *data, byte count) {  // Read consecutive registers into the supplied array.
  const byte writeAddress = mpuAddress << 1;           // Shift the address left to leave the write bit at zero.
  bool ok = i2cStart() && i2cWriteByte(writeAddress) && i2cWriteByte(reg)  // Start a write and select the first register to read.
         && i2cStart() && i2cWriteByte(writeAddress | 1);  // Send a repeated START with the read bit set to one.

  for (byte i = 0; ok && i < count; i++) {             // Continue until all bytes arrive or an error occurs.
    ok = i2cReadByte(data[i], i + 1 < count);          // Request another byte unless this is the last one.
  }                                                    // Finish reading the requested registers.

  return i2cStop() && ok;                              // Always send STOP and check the whole transfer.
}                                                      // Finish the register read.

bool writeRegister(byte reg, byte data) {              // Write one value to a sensor register.
  const bool ok = i2cStart() && i2cWriteByte(mpuAddress << 1)  // Start the transfer and send the sensor's write address.
               && i2cWriteByte(reg) && i2cWriteByte(data);  // Send the register number followed by its new value.
  return i2cStop() && ok;                              // Send STOP and check that all steps succeeded.
}                                                      // Finish the register write.

bool configureMpu() {                                  // Find the MPU-6050 and configure its measurement ranges.
  byte who = 0;                                        // Reserve a byte for the sensor identification value.
  if (!readRegisters(0x75, &who, 1) || who != 0x68) {  // Try reading WHO_AM_I at the first address, 0x68.
    mpuAddress = 0x69;                                 // Try address 0x69 if the first check failed.
    if (!readRegisters(0x75, &who, 1) || who != 0x68) return false;  // Expect the same device ID of 0x68 at either address.
  }                                                    // Finish checking the two possible addresses.

  if (!writeRegister(0x6B, 0x01)) return false;        // Wake the sensor and select the X gyro clock.
  delay(100);                                          // Wait 100 ms for the sensor to stabilise.
  return writeRegister(0x1A, 0x03) &&                  // Set the digital low-pass filter to reduce noise.
         writeRegister(0x19, 0x09) &&                  // Divide the 1 kHz sample rate by 10 to obtain 100 Hz.
         writeRegister(0x1B, 0x10) &&                  // Select a gyroscope range of +/-1000 degrees per second.
         writeRegister(0x1C, 0x00);                    // Select +/-2 g and return success if all settings worked.
}                                                      // Finish configuring the MPU-6050.

int16_t signedWord(byte highByte, byte lowByte) {      // Combine two sensor bytes into one signed reading.
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);  // Shift the upper byte by eight bits and add the lower byte.
}                                                      // Finish converting the raw value.

bool readMotion(Motion &motion) {                      // Read the accelerometer and gyroscope in one transfer.
  byte data[14];                                       // Reserve 14 bytes for acceleration, temperature and gyro data.
  if (!readRegisters(0x3B, data, sizeof(data))) return false;  // Read from 0x3B onwards and report any transfer failure.

  const float accelLsbPerG = 16384.0f;                 // At +/-2 g, 16384 raw counts represent 1 g.
  motion.acceleration.x = signedWord(data[0], data[1]) / accelLsbPerG;  // Convert the X acceleration reading to g.
  motion.acceleration.y = signedWord(data[2], data[3]) / accelLsbPerG;  // Convert the Y acceleration reading to g.
  motion.acceleration.z = signedWord(data[4], data[5]) / accelLsbPerG;  // Convert the Z acceleration reading to g.
  motion.gyroRate.x = signedWord(data[8], data[9]) / gyroLsbPerDegPerSec;  // Skip temperature bytes 6 and 7 and convert X rate to deg/s.
  motion.gyroRate.y = signedWord(data[10], data[11]) / gyroLsbPerDegPerSec;  // Convert the Y rotation rate to degrees per second.
  motion.gyroRate.z = signedWord(data[12], data[13]) / gyroLsbPerDegPerSec;  // Convert the Z rotation rate to degrees per second.
  return true;                                         // Report that the motion sample is ready.
}                                                      // Finish reading the sensor.

float vectorLength(const Vector3 &vector) {            // Calculate the length of a three-axis vector.
  return sqrtf(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);  // Take the square root of the sum of the squared components.
}                                                      // Finish the length calculation.

bool calibrateOnLevelFloor() {                         // Set the level reference while the robot is stationary.
  const unsigned int samples = 120;                    // Use 120 readings to reduce the effect of noise.
  Vector3 gravitySum = {0.0f, 0.0f, 0.0f};             // Start the acceleration totals at zero.
  Vector3 gyroSum = {0.0f, 0.0f, 0.0f};                // Start the gyroscope totals at zero.

  for (unsigned int i = 0; i < samples; i++) {         // Collect each calibration sample in turn.
    Motion motion;                                     // Reserve space for one sensor sample.
    if (!readMotion(motion)) return false;             // Cancel calibration if the sensor read fails.
    gravitySum.x += motion.acceleration.x;             // Add the X acceleration to its total.
    gravitySum.y += motion.acceleration.y;             // Add the Y acceleration to its total.
    gravitySum.z += motion.acceleration.z;             // Add the Z acceleration to its total.
    gyroSum.x += motion.gyroRate.x;                    // Add the stationary X rotation rate to its total.
    gyroSum.y += motion.gyroRate.y;                    // Add the stationary Y rotation rate to its total.
    gyroSum.z += motion.gyroRate.z;                    // Add the stationary Z rotation rate to its total.
    delay(10);                                         // Wait 10 ms before continuing.
  }                                                    // Finish collecting calibration samples.

  const float gravityLength = vectorLength(gravitySum);  // Find the magnitude of the summed acceleration vector.
  if (gravityLength < 0.8f * samples || gravityLength > 1.2f * samples) return false;  // Reject a mean vector magnitude outside 0.8 to 1.2 g.

  levelGravity = {gravitySum.x / gravityLength,        // Divide the X total by the length to get a unit direction.
                  gravitySum.y / gravityLength,        // Use the same length to scale the Y component.
                  gravitySum.z / gravityLength};       // Complete the level reference with the Z component.
  estimatedGravity = levelGravity;                     // Start the tilt estimate at the calibrated level direction.
  gyroBias = {gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples};  // Average the three rate totals to obtain each gyro offset.
  tiltDeg = 0.0f;                                      // Set the initial tilt relative to the floor to zero.
  return true;                                         // Report successful calibration.
}                                                      // Finish setting the level reference.

void updateTilt(const Motion &motion, float dt) {      // Estimate tilt using the time since the last sensor reading.
  const float rotationX = (motion.gyroRate.x - gyroBias.x) * dt / degreesPerRadian;  // Remove X bias and convert the rotation over dt to radians.
  const float rotationY = (motion.gyroRate.y - gyroBias.y) * dt / degreesPerRadian;  // Compute the corrected Y rotation in radians.
  const float rotationZ = (motion.gyroRate.z - gyroBias.z) * dt / degreesPerRadian;  // Compute the corrected Z rotation in radians.

  // Predict the gravity direction in the sensor frame using the gyro.
  Vector3 gravity = {                                  // Build the predicted gravity vector for this sample.
    estimatedGravity.x + rotationZ * estimatedGravity.y - rotationY * estimatedGravity.z,  // Update X using rotation about the Y and Z axes.
    estimatedGravity.y + rotationX * estimatedGravity.z - rotationZ * estimatedGravity.x,  // Update Y using rotation about the X and Z axes.
    estimatedGravity.z + rotationY * estimatedGravity.x - rotationX * estimatedGravity.y  // Update Z using rotation about the X and Y axes.
  };                                                   // Finish predicting the gravity direction.

  // Use accelerometer correction when the measured magnitude is near 1 g.
  const float accelerationLength = vectorLength(motion.acceleration);  // Find the magnitude of the measured acceleration in g.
  if (accelerationLength >= 0.8f && accelerationLength <= 1.2f) {  // Use accelerometer data only when it is close to 1 g.
    const float gyroWeight = tiltFilterTauSeconds / (tiltFilterTauSeconds + dt);  // Set the fraction of the gyro prediction to keep.
    const float accelWeight = (1.0f - gyroWeight) / accelerationLength;  // Scale the remaining weight by the acceleration magnitude.
    gravity.x = gyroWeight * gravity.x + accelWeight * motion.acceleration.x;  // Blend predicted and measured X components.
    gravity.y = gyroWeight * gravity.y + accelWeight * motion.acceleration.y;  // Blend predicted and measured Y components.
    gravity.z = gyroWeight * gravity.z + accelWeight * motion.acceleration.z;  // Blend predicted and measured Z components.
  }                                                    // Keep the gyro prediction alone if acceleration was too high or low.

  const float gravityLength = vectorLength(gravity);   // Find the length of the corrected gravity vector.
  estimatedGravity = {gravity.x / gravityLength,       // Divide X by the length to restore a unit vector.
                      gravity.y / gravityLength,       // Scale Y by the same length.
                      gravity.z / gravityLength};      // Scale Z and save the new gravity direction.

  const float alignment = estimatedGravity.x * levelGravity.x +  // Start the dot product with the level reference.
                          estimatedGravity.y * levelGravity.y +  // Add the Y contribution to the alignment.
                          estimatedGravity.z * levelGravity.z;  // Add the Z contribution to obtain the cosine of the tilt.
  tiltDeg = acosf(fminf(1.0f, fmaxf(-1.0f, alignment))) * degreesPerRadian;  // Limit rounding errors before converting the angle to degrees.
}                                                      // Finish estimating tilt.

void enterPhase(Phase next) {                          // Switch the robot to a new stage of the run.
  phase = next;                                        // Save the new stage.
  phaseStartedAt = millis();                           // Record the time this stage began.
  conditionSince = 0;                                  // Reset the timer for continuous conditions.
  lastDisplayAt = phaseStartedAt - displayIntervalMs;  // Make the next LCD update due immediately.
}                                                      // Finish changing stages.

bool heldLongEnough(bool condition, unsigned long now, unsigned long duration) {  // Check whether a condition stayed true for the required time.
  if (!condition) {                                    // Check whether the condition was interrupted.
    conditionSince = 0;                                // Clear the timer so the next attempt starts from zero.
    return false;                                      // Report that the condition has not been met.
  }                                                    // Finish handling an interrupted condition.

  if (conditionSince == 0) conditionSince = now;       // Record the first time the condition became true.
  return now - conditionSince >= duration;             // Compare the uninterrupted time with the required duration.
}                                                      // Finish the timing check.

void showMotion() {                                    // Show the current stage and measurements on the LCD.
  clearRow(0);                                         // Clear the first row for the angle.
  const bool showLiveAngle = phase == Driving || phase == OnRamp;  // Show live tilt only while approaching or climbing.
  lcd.print(showLiveAngle ? F("Ramp: ") : F("Peak: "));  // Choose the label for live tilt or the highest recorded tilt.
  lcd.print(showLiveAngle ? tiltDeg : peakRampDeg, 1);  // Print the selected angle to one decimal place.
  lcd.print(F(" deg"));                                // Show that the angle is in degrees.

  clearRow(1);                                         // Clear the second row for the robot's status.
  switch (phase) {                                     // Select the message for the current stage.
    case Driving: lcd.print(F("Approaching ramp")); break;  // Show that the robot is moving towards the ramp.
    case OnRamp: lcd.print(F("Climbing")); break;      // Show that the robot is on the ramp.
    case CrestStop: lcd.print(F("Top: stopped")); break;  // Show that the robot has stopped at the top.
    case Turning:                                      // Use the angle display while the motors are turning.
    case TurnSettling:                                 // Keep showing the angle as the robot settles.
    case Finished:                                     // Use the same display for the final result.
      lcd.print(phase == Finished ? F("Done ") : F("Turn "));  // Print Done after the turn or Turn while measuring.
      lcd.print(fabsf(turnDegrees), 0);                // Display the absolute turn angle to the nearest degree.
      lcd.print(F(" deg"));                            // Label the rotation angle in degrees.
      break;                                           // Finish the shared turn display.
    default: break;                                    // Leave this row blank for other stages.
  }                                                    // Finish choosing the status message.

  lastDisplayAt = millis();                            // Save the refresh time to schedule the next update.
}                                                      // Finish updating the LCD.

void setup() {                                         // Run the hardware setup once after power-up or reset.
  const byte motorPins[] = {IN1, IN2, IN3, IN4};       // Group the four motor control pins together.
  for (byte pin : motorPins) {                         // Configure each motor input in turn.
    digitalWrite(pin, LOW);                            // Set the output latch low before enabling the pin.
    pinMode(pin, OUTPUT);                              // Let the Uno drive this motor input.
  }                                                    // Finish setting all four motor outputs to low.

  configureRightMotorPwm();                            // Set up the timer for right wheel speed control.
  lcd.begin(16, 2);                                    // Initialise the LCD with 16 columns and two rows.
  // Write the output latch LOW before switching these pins to open drain.
  digitalWrite(mpuSdaPin, LOW);                        // Prepare D11 to drive SDA low when selected as an output.
  digitalWrite(mpuSclPin, LOW);                        // Prepare D12 to drive SCL low when selected as an output.
  i2cRelease(mpuSdaPin);                               // Release the data line so its pull-up can raise it.
  i2cRelease(mpuSclPin);                               // Release the clock line so its pull-up can raise it.

  if (!configureMpu()) {                               // Check whether sensor detection or configuration failed.
    failAndStop(F("MPU not found"));                   // Stop the motors and display the sensor fault.
    return;                                            // Leave setup without showing the start prompt.
  }                                                    // Finish checking the sensor.

  lcd.print(F("Press SELECT"));                        // Ask the user to press SELECT.
  lcd.setCursor(0, 1);                                 // Move to the first column of the second row.
  lcd.print(F("On level floor"));                      // Remind the user to start on a level surface.
}                                                      // Finish the startup sequence.

void loop() {                                          // Repeat the control routine while the Uno has power.
  if (phase == Finished || phase == Fault) return;     // Keep the final result or fault on screen until reset.

  if (phase == Ready) {                                // Wait for the start command while the robot is idle.
    const int reading = analogRead(keypadPin);         // Read the keypad voltage as a number from 0 to 1023.
    if (!heldLongEnough(reading >= 600 && reading < 800, millis(), 50)) return;  // Require a SELECT reading of 600 to 799 for 50 ms.

    clearRow(0);                                       // Clear the start prompt.
    lcd.print(F("Calibrating"));                       // Show that calibration is in progress.
    clearRow(1);                                       // Clear the second row.
    lcd.print(F("Keep car still"));                    // Ask the user to keep the robot still during calibration.

    if (!calibrateOnLevelFloor()) {                    // Check whether the level calibration failed.
      failAndStop(F("MPU read error"));                // Stop and display an error if calibration was unsuccessful.
      return;                                          // Skip the motor start after a failed calibration.
    }                                                  // Finish checking the calibration result.

    forwardHeadingErrorDeg = 0.0f;                     // Use the initial direction as the desired heading.
    driveMotors(1, 1);                                 // Drive both wheels forward.
    enterPhase(Driving);                               // Begin the approach to the ramp.
    driveStartedAt = phaseStartedAt;                   // Start the combined approach and climb timeout.
    lastSampleUs = micros();                           // Record the starting time for the first motion sample.
    return;                                            // Wait for the next loop pass before sampling.
  }                                                    // Finish handling the start command.

  const unsigned long sampleUs = micros();             // Read the current time in microseconds.
  const unsigned long elapsedUs = sampleUs - lastSampleUs;  // Find the time since the previous sample.
  if (elapsedUs < sampleIntervalUs) return;            // Wait until at least 10 ms has passed.
  if (elapsedUs > maxSampleGapUs) {                    // Check whether the gap exceeded 100 ms.
    failAndStop(F("Sample timeout"));                  // Stop because the readings are too far apart.
    return;                                            // Skip all remaining calculations for this pass.
  }                                                    // Finish the sample timing check.

  Motion motion;                                       // Reserve space for the latest motion readings.
  if (!readMotion(motion)) {                           // Check whether the sensor read failed.
    failAndStop(F("MPU read error"));                  // Stop the motors and show the read error.
    return;                                            // Skip further processing without a valid sample.
  }                                                    // Finish checking the sensor read.
  lastSampleUs = sampleUs;                             // Save this sample time for the next interval.

  const unsigned long now = millis();                  // Read the time in milliseconds for stage timing.
  const float dt = elapsedUs / 1000000.0f;             // Convert the sample interval to seconds.
  updateTilt(motion, dt);                              // Calculate the tilt relative to the calibrated floor.

  if (phase == Driving || phase == OnRamp) {           // Apply these checks during the approach and climb.
    if (now - driveStartedAt >= climbTimeoutMs) {      // Check the 20-second limit measured from the start of driving.
      failAndStop(phase == Driving ? F("Ramp not seen") : F("Top not seen"));  // Report whether the ramp or its top was missed.
      return;                                          // Skip steering after the timeout.
    }                                                  // Finish the driving time check.
    correctForwardHeading(motion, dt);                 // Use the gyroscope to correct the robot's heading.
  }                                                    // Finish the checks shared by both driving stages.

  switch (phase) {                                     // Choose the action for the current stage.
    case Driving:                                      // Look for the start of the ramp.
      if (heldLongEnough(tiltDeg >= rampEnterDeg, now, rampConfirmMs)) {  // Confirm a tilt of at least 6 degrees for 80 ms.
        peakRampDeg = tiltDeg;                         // Start the peak measurement with this tilt.
        enterPhase(OnRamp);                            // Mark the robot as climbing.
      }                                                // Finish checking for the ramp.
      break;                                           // End the approach stage for this pass.

    case OnRamp:                                       // Track the climb and look for the top.
      peakRampDeg = fmaxf(peakRampDeg, tiltDeg);       // Keep the larger of the previous peak and the new tilt.
      if (tiltDeg <= flatPitchDeg) {                   // Treat a return to 5 degrees or less as the top.
        driveMotors(0, 0);                             // Stop both motors at the top.
        enterPhase(CrestStop);                         // Start the four-second pause.
      }                                                // Finish checking for the top.
      break;                                           // End the climbing stage for this pass.

    case CrestStop:                                    // Keep the robot still at the top of the ramp.
      if (now - phaseStartedAt >= crestSettleMs) {     // Check that the four-second pause has elapsed.
        turnDegrees = 0.0f;                            // Start measuring rotation from zero degrees.
        previousYawRate = 0.0f;                        // Use zero as the rotation rate before the turn.
        // Turn clockwise with the left wheels forward and right wheels reversed.
        driveMotors(1, -1);                            // Drive the left wheel forward and the right wheel backward.
        enterPhase(Turning);                           // Begin timing the clockwise turn.
        lastSampleUs = micros();                       // Time the next sample from the start of rotation.
      }                                                // Finish checking the pause duration.
      break;                                           // End the waiting stage for this pass.

    case Turning:                                      // Measure rotation while the motors drive the turn.
    case TurnSettling: {                               // Continue measuring as the robot comes to rest.
      const float yawRate = motion.gyroRate.z - gyroBias.z;  // Subtract the stationary offset from the Z rotation rate.
      turnDegrees += 0.5f * (previousYawRate + yawRate) * dt;  // Add the average of two rates times dt to the turn angle.
      previousYawRate = yawRate;                       // Save this rate for the next angle calculation.

      if (phase == Turning) {                          // Check the stopping conditions while the wheels are powered.
        if (fabsf(turnDegrees) >= turnTargetDeg - turnBrakeLeadDeg) {  // Stop at 360 minus 20 degrees to allow for extra rotation.
          driveMotors(0, 0);                           // Switch off both motors at the braking threshold.
          enterPhase(TurnSettling);                    // Begin the final 150 ms measurement period.
        } else if (now - phaseStartedAt >= turnTimeoutMs) {  // Check if the turn has taken 8 seconds without reaching the threshold.
          failAndStop(F("Turn timeout"));              // Stop the robot and display the turn timeout.
          return;                                      // Skip the normal display update to preserve the error.
        }                                              // Finish testing the powered turn.
      } else if (now - phaseStartedAt >= turnSettleMs) {  // Check whether the 150 ms settling period has elapsed.
        enterPhase(Finished);                          // Keep the final measured angle and end the run.
      }                                                // Finish handling the two parts of the turn.
      break;                                           // End turn processing for this pass.
    }                                                  // Close the section shared by turning and settling.

    default: break;                                    // Take no further action for any other stage.
  }                                                    // Finish choosing the action for this stage.

  if (millis() - lastDisplayAt >= displayIntervalMs) showMotion();  // Refresh the LCD when due or immediately after a stage change.
}                                                      // Finish one pass through the control loop.
