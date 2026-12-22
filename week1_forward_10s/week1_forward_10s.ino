// ===== Car: Forward for 10 seconds at adjustable speed =====
// L298N: ENA -> D3 (hardware PWM) = RIGHT wheels
// ENB -> D2 (software PWM) = LEFT wheels
// IN1-IN4 -> A1-A4 (IN1/IN2 flipped to match motor wiring)
// LCD Keypad Shield (uses D4-D9)
// Press RST on the shield to run it again

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ===================================
// CHANGE THESE NUMBERS: 0 to 255
// If the car curves LEFT -> lower RIGHT_SPEED (or raise LEFT_SPEED)
// If the car curves RIGHT -> lower LEFT_SPEED (or raise RIGHT_SPEED)
// Below ~120 the motors may not move
// ===================================
const int LEFT_SPEED = 255;
const int RIGHT_SPEED = 170;                                               ;

const unsigned long RUN_TIME = 10000; // 10 seconds in milliseconds

const int ENA = 3; // RIGHT wheels
const int ENB = 2; // LEFT wheels
const int IN1 = A1;
const int IN2 = A2;
const int IN3 = A3;
const int IN4 = A4;

const unsigned long PWM_PERIOD = 2000; // 2000 us = 500 Hz for software PWM on D2

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("L:");
  lcd.print(LEFT_SPEED);
  lcd.print(" R:");
  lcd.print(RIGHT_SPEED);
  lcd.setCursor(0, 1);
  lcd.print("Starting in 3s");
  delay(3000);

  // ---- Direction: forward ----
  digitalWrite(IN1, LOW); // flipped to match motor wiring
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  // ---- RIGHT wheels: hardware PWM on D3 ----
  analogWrite(ENA, RIGHT_SPEED);

  lcd.clear();
  lcd.print("FWD L:");
  lcd.print(LEFT_SPEED);
  lcd.print(" R:");
  lcd.print(RIGHT_SPEED);

  // ---- LEFT wheels: software PWM on D2 for 10 seconds ----
  unsigned long onTime = (PWM_PERIOD * LEFT_SPEED) / 255;
  unsigned long start = millis();
  int lastShown = -1;

  while (millis() - start < RUN_TIME) {
    int secondsLeft = (RUN_TIME - (millis() - start)) / 1000 + 1;
    if (secondsLeft != lastShown) {
      lcd.setCursor(0, 1);
      lcd.print("Time left: ");
      lcd.print(secondsLeft);
      lcd.print("s ");
      lastShown = secondsLeft;
    }

    if (onTime > 0) {
      digitalWrite(ENB, HIGH);
      delayMicroseconds(onTime);
    }
    if (onTime < PWM_PERIOD) {
      digitalWrite(ENB, LOW);
      delayMicroseconds(PWM_PERIOD - onTime);
    }
  }

  // ---- Stop ----
  stopCar();
  lcd.clear();
  lcd.print("STOP");
  lcd.setCursor(0, 1);
  lcd.print("RST to repeat");
}

void loop() {
  // Remain stopped
}

void stopCar() {
  digitalWrite(ENA, LOW);
  digitalWrite(ENB, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
