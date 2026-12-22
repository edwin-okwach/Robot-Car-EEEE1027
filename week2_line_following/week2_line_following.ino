#include <Arduino.h>
#include <LiquidCrystal.h>

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---- L298 motor driver pins ----
const int ENB = 11;
const int IN3 = A4;
const int IN4 = A5;

const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;

// ---- Speeds (0-255) ----
const int MOTOR_SPEED = 95;      // straight driving (unchanged)
const int PIVOT_FWD   = 130;     // CHANGED: outside wheel in a turn (extra torque)
const int TURN_SPEED  = -120;    // CHANGED: inside wheel reverses
const unsigned long TURN_HOLD_MS = 200;  // CHANGED: keep turning this long after the sensor leaves the tape

// CHANGED: short burst at start so low speed still gets the wheels moving
const int KICK_SPEED = 200;
const unsigned long KICK_MS = 40;

// Nudge by 5-10 if the car drifts on a straight
const int TRIM_A = 0;   // ENA side
const int TRIM_B = 0;   // ENB side

// Set true if a side spins backward (don't also swap the wires)
const bool FLIP_A = false;   // IN1/IN2 side
const bool FLIP_B = false;   // IN3/IN4 side

// ---- IR line sensors ----
const int LEFT_SENSOR  = 12;
const int RIGHT_SENSOR = 13;
const int DETECTED = LOW;      // veroboards go LOW over black

const bool SHOW_SENSOR_STATUS = true;

// ---- Wheel encoders ----
const int LEFT_ENCODER  = 2;
const int RIGHT_ENCODER = A1;

const int SLOTS_PER_DISC = 20;
const float WHEEL_DIAMETER_CM = 2.5;   // measure your actual wheel!
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / SLOTS_PER_DISC;
const unsigned long MIN_PULSE_US = 500;

// ---- Buttons and states ----
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT };
enum State { SETTING, RUNNING, PAUSED, FINISHED };

State = SETTING;
Button lastButton = NONE;

// ---- Timer setting ----
int values[2] = {1, 0};   // default 01:00
const int maxVals[2] = {90, 59};
int selected = 0;

// ---- Countdown ----
unsigned long remaining = 0;
unsigned long lastTick = 0;

// ---- Time's up blinking ----
unsigned long lastBlink = 0;
bool blinkOn = false;

// ---- Display refresh ----
unsigned long lastDisplayDraw = 0;

// ---- CHANGED: turn commitment ----
int turnDir = 0;                 // -1 = turning left, +1 = turning right, 0 = none
unsigned long turnStart = 0;

// ---- Encoder counters ----
volatile unsigned long leftPulses = 0;
volatile unsigned long rightPulses = 0;
volatile unsigned long lastLeftUs = 0;
volatile unsigned long lastRightUs = 0;

// ---------- Encoder interrupts ----------

void leftEncoderISR();
void resetDistance();
float readDistanceM();
void setMotorSide(int a, int b, int en, int speed, bool flip);
int withTrim(int speed, int trim);
void drive(int speedA, int speedB);
void driveForward();
void stopMotors();
void steer(bool leftHit, bool rightHit);
Button readButton();
unsigned long valuesToSeconds();
void printTwoDigits(unsigned long n);
void showTime(unsigned long total);
void showMessage(const char* msg);
void showDistance();
void showSensors(bool leftHit, bool rightHit);
void showSetting();
void handleSetting(Button b);
void updateCountdown();
void setup();
void loop();
void leftEncoderISR() {
  unsigned long now = micros();
  if (now - lastLeftUs >= MIN_PULSE_US) {
    leftPulses++;
    lastLeftUs = now;
  }
}

ISR(PCINT1_vect) {
  static bool lastLevel = false;
  bool level = digitalRead(RIGHT_ENCODER);

  if (level && !lastLevel) {
    unsigned long now = micros();
    if (now - lastRightUs >= MIN_PULSE_US) {
      rightPulses++;
      lastRightUs = now;
    }
  }
  lastLevel = level;
}

// ---------- Distance measurement ----------

void resetDistance() {
  noInterrupts();
  leftPulses = 0;
  rightPulses = 0;
  interrupts();
}

float readDistanceM() {
  noInterrupts();
  unsigned long l = leftPulses;
  unsigned long r = rightPulses;
  interrupts();

  float avgPulses = (l + r) / 2.0;
  return avgPulses * CM_PER_PULSE / 100.0;
}

// ---------- Motor control ----------

// speed > 0 = forward, speed < 0 = reverse
void setMotorSide(int a, int b, int en, int speed, bool flip) {
  speed = constrain(speed, -255, 255);
  bool fwd = (speed >= 0) != flip;
  digitalWrite(a, fwd ? HIGH : LOW);
  digitalWrite(b, fwd ? LOW : HIGH);
  analogWrite(en, abs(speed));
}

// Trim only applies when moving forward
int withTrim(int speed, int trim) {
  return (speed > 0) ? speed + trim : speed;
}

void drive(int speedA, int speedB) {
  setMotorSide(IN1, IN2, ENA, withTrim(speedA, TRIM_A), FLIP_A);
  setMotorSide(IN3, IN4, ENB, withTrim(speedB, TRIM_B), FLIP_B);
}

// CHANGED: short kick, then normal speed
void driveForward() {
  drive(KICK_SPEED, KICK_SPEED);
  delay(KICK_MS);
  drive(MOTOR_SPEED, MOTOR_SPEED);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// ---------- Line following ----------

// Side A (ENA) = left, side B (ENB) = right.
// CHANGED: a turn keeps going for TURN_HOLD_MS after the sensor leaves
// the tape, so the car can complete a 90 degree corner.
// If the car turns AWAY from the line, swap the two drive() calls in the turn branches.
void steer(bool leftHit, bool rightHit) {
  unsigned long now = millis();

  if (leftHit && !rightHit)      { turnDir = -1; turnStart = now; }
  else if (rightHit && !leftHit) { turnDir = +1; turnStart = now; }
  else if (turnDir != 0 && now - turnStart >= TURN_HOLD_MS) {
    turnDir = 0;                 // turn finished
  }

  if (turnDir == -1)      drive(TURN_SPEED, PIVOT_FWD);   // pivot left
  else if (turnDir == +1) drive(PIVOT_FWD, TURN_SPEED);   // pivot right
  else                    drive(MOTOR_SPEED, MOTOR_SPEED);
}

// ---------- Buttons ----------

Button readButton() {
  int val = analogRead(A0);

  if (val < 50)  return RIGHT;
  if (val < 250) return UP;
  if (val < 450) return DOWN;
  if (val < 650) return LEFT;
  if (val < 850) return SELECT;

  return NONE;
}

// ---------- Display helpers ----------

unsigned long valuesToSeconds() {
  return (unsigned long)values[0] * 60UL + (unsigned long)values[1];
}

void printTwoDigits(unsigned long n) {
  if (n < 10) lcd.print('0');
  lcd.print(n);
}

void showTime(unsigned long total) {
  lcd.setCursor(0, 0);
  printTwoDigits(total / 60UL);
  lcd.print(':');
  printTwoDigits(total % 60UL);
}

void showMessage(const char* msg) {
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(msg);
}

void showDistance() {
  char buf[12];
  dtostrf(readDistanceM(), 6, 2, buf);
  lcd.setCursor(6, 0);
  lcd.print(buf);
  lcd.print('m');
}

void showSensors(bool leftHit, bool rightHit) {
  lcd.setCursor(14, 0);
  lcd.print(leftHit ? 'L' : '-');
  lcd.print(rightHit ? 'R' : '-');
}

void showSetting() {
  showTime(valuesToSeconds());
  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(selected * 3, 1);
  lcd.print("^^");
  lcd.setCursor(9, 1);
  lcd.print("SEL=Go");
}

// ---------- State logic ----------

void handleSetting(Button b) {
  switch (b) {
    case UP:
      values[selected]++;
      if (values[selected] > maxVals[selected]) values[selected] = 0;
      break;

    case DOWN:
      values[selected]--;
      if (values[selected] < 0) values[selected] = maxVals[selected];
      break;

    case RIGHT:
    case LEFT:
      selected = (selected + 1) % 2;
      break;

    case SELECT:
      remaining = valuesToSeconds();
      if (remaining > 0) {
        showTime(remaining);
        showMessage("Starting...");
        delay(1000);
        resetDistance();
        state = RUNNING;
        lastTick = millis();
        turnDir = 0;              // CHANGED
        driveForward();
        showMessage("SEL=Pause L=Stop");
        return;
      }
      break;

    default:
      break;
  }
  showSetting();
}

// ---------- Countdown ----------

void updateCountdown() {
  if (millis() - lastTick >= 1000UL) {
    lastTick += 1000UL;
    remaining--;
    showTime(remaining);

    if (remaining == 0) {
      stopMotors();
      state = FINISHED;
      blinkOn = true;
      lastBlink = millis();
      showMessage("** TIME'S UP **");
    }
  }
}

// ---------- Setup ----------

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopMotors();

  pinMode(LEFT_SENSOR, INPUT);
  pinMode(RIGHT_SENSOR, INPUT);

  // Left encoder: D2 external interrupt
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftEncoderISR, RISING);

  // Right encoder: A1 pin-change interrupt
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  PCICR  |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT9);

  lcd.begin(16, 2);
  showSetting();
  showDistance();
}

// ---------- Main loop ----------

void loop() {
  Button = readButton();

  bool leftHit  = (digitalRead(LEFT_SENSOR)  == DETECTED);
  bool rightHit = (digitalRead(RIGHT_SENSOR) == DETECTED);

  bool newPress = (button != NONE && lastButton == NONE);

  switch (state) {

    case SETTING:
      if (newPress) handleSetting(button);
      break;

    case RUNNING:
      if (newPress && button == SELECT) {
        stopMotors();
        state = PAUSED;
        showMessage("SEL=Go  L=Stop");
      } else if (newPress && button == LEFT) {
        stopMotors();
        state = SETTING;
        showSetting();
      } else {
        updateCountdown();
        if (state == RUNNING) steer(leftHit, rightHit);
      }
      break;

    case PAUSED:
      if (newPress && button == SELECT) {
        state = RUNNING;
        lastTick = millis();
        turnDir = 0;              // CHANGED
        driveForward();
        showMessage("SEL=Pause L=Stop");
      } else if (newPress && button == LEFT) {
        state = SETTING;
        showSetting();
      }
      break;

    case FINISHED:
      if (millis() - lastBlink >= 500UL) {
        lastBlink = millis();
        blinkOn = !blinkOn;
        showMessage(blinkOn ? "** TIME'S UP **" : "");
      }
      if (newPress && button == SELECT) {
        state = SETTING;
        showSetting();
      }
      break;
  }

  // CHANGED: 300 ms (was 200) so slow LCD writes interrupt steering less
  if (millis() - lastDisplayDraw >= 300UL) {
    lastDisplayDraw = millis();
    showDistance();
    if (SHOW_SENSOR_STATUS) showSensors(leftHit, rightHit);
  }

  lastButton = button;
  delay(2);                       // CHANGED: was 20, so it reacts about 10x faster
}
