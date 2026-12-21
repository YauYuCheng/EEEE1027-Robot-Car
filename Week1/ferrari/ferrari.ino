#include <LiquidCrystal.h>

// Initialize the LCD library using standard LCD Keypad Shield pins (8, 9, 4, 5, 6, 7)
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Motor control and enable pins:
// OUT 3 & 4 (controlled by IN3/IN4) are the LEFT side
// OUT 1 & 2 (controlled by IN1/IN2) are the RIGHT side
const int in1 = A1;  // Right motor forward
const int in2 = A2;  // Right motor backward
const int in3 = A3;  // Left motor forward
const int in4 = A4;  // Left motor backward
const int ena = 3;   // ENA connected to Digital 3 -> Controls RIGHT side (out1 & out2) speed
const int enb = 2;   // ENB connected to Digital 2 -> Controls LEFT side (out 3 & out4) speed

// ==========================================
// INDEPENDENT SPEED CONTROL (PWM: 0 to 255)
// ==========================================
int rightSpeed = 129;  // Speed for the RIGHT side (controlled by ENA)
int leftSpeed  = 129;  // Speed for the LEFT side (controlled by ENB) min speed 125

void setup() {
  // Set up the LCD's number of columns and rows:
  lcd.begin(16, 2);
  
  // Set all motor control and enable pins as outputs
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);
  pinMode(ena, OUTPUT);
  pinMode(enb, OUTPUT);

  // Startup message on LCD
  lcd.setCursor(0, 0);
  lcd.print("Robot Starting..");
  delay(1000);
  lcd.clear();
}

void loop() {
  // 1. Apply independent speeds using PWM to each enable pin
  analogWrite(ena, rightSpeed);  // ENA controls right side
  analogWrite(enb, leftSpeed);   // ENB controls left side

  // 2. Command all motors to move forward
  // Left side (IN3/IN4)
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
  
  // Right side (IN1/IN2)
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);

  // 3. Count from 1 to 10 on the LCD (1 second per count = 10 seconds total)
  for (int i = 1; i <= 10; i++) {
    lcd.setCursor(0, 0);
    lcd.print("Moving Forward  ");
    
    lcd.setCursor(0, 1);
    lcd.print("Count: ");
    lcd.print(i);
    if (i < 10) lcd.print(" "); // Clears any leftover digit artifacts
    
    delay(1000); // Wait 1 second for each count
  }

  // 4. Stop the motors completely after 10 seconds
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  analogWrite(ena, 0);
  analogWrite(enb, 0);

  // Display completion message on the LCD
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Time's Up!");
  lcd.setCursor(0, 1);
  lcd.print("Robot Stopped.");

  // Halt the program completely. 
  // To run it again, turn your power switch off and back on (or press the reset button).
  while (true) {
    // Do nothing
  }
}
