// car_merged.ino + LCD keypad shield showing TIME and DISTANCE.
//   Both LEDs lit     -> forward
//   Left LED not lit  -> pivot left  (left wheels back, right wheels forward)
//   Right LED not lit -> pivot right (right wheels back, left wheels forward)
//   Both LEDs not lit -> corner or finish bar (see the finish check in loop())
//
// Left sensor = D13, right sensor = D12.
//
// AUTO-CALIBRATION: at power-up the motors stay OFF for 3 seconds.
// Keep BOTH sensor LEDs LIT during that time.

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // RS, EN, D4, D5, D6, D7
const int LCD_BACKLIGHT = 10;

// Sensor circuit outputs (LM358)
const int SENSOR_RIGHT = 12;
const int SENSOR_LEFT  = 13;

// Channel A = RIGHT motors (OUT1 / OUT2)
const int ENA = 3;    // PWM
const int IN1 = 2;
const int IN2 = A1;

// Channel B = LEFT motors (OUT3 / OUT4)
const int ENB = 11;   // PWM
const int IN3 = A2;
const int IN4 = A3;

// Speeds 0-255
int M1_Speed = 70;               // forward speed, right motors (channel A)
int M2_Speed = 80;               // forward speed, left motors (channel B)
int LeftRotationSpeed  = 200;    // pivot speed, left motors
int RightRotationSpeed = 200;    // pivot speed, right motors

// Backup flags. If a side does the opposite of what you want, set its flag to true.
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = false;

// Pin level measured at startup while each LED is lit
int litLeft  = HIGH;
int litRight = HIGH;

unsigned long lastPrint = 0;
unsigned long lastLCD = 0;

bool pausing = false;   // CHANGED: moved up so updateOdometry() can see it

// =============================================
// DISTANCE AND TIME ESTIMATE
// =============================================
// No encoder is fitted, so distance is estimated from the speed commands.
// CALIBRATE: V_MAX_CM_S, DEADBAND, TAU_MS.

const float V_MAX_CM_S = 200;   // wheel speed at PWM 255, in cm/s (looks high: measure yours)
const int   DEADBAND   = 40;    // PWM below which the wheels do not turn
const float TAU_MS     = 150.0; // how fast the car speeds up / slows down (ms)

// Time stops counting after the car has been stopped this long
const unsigned long FREEZE_AFTER_STOP_MS = 1000;

int cmdLeft  = 0;        // last signed PWM sent to the left motors
int cmdRight = 0;        // last signed PWM sent to the right motors
float vLeft  = 0;        // modeled wheel speeds, cm/s
float vRight = 0;
float distanceCm = 0;

unsigned long lastOdoMs = 0;
bool started = false;
bool frozen = false;
unsigned long startMs = 0;
unsigned long stopSince = 0;
unsigned long freezeAt = 0;
unsigned long frozenElapsed = 0;

float targetSpeed(int cmd) {
  int mag = abs(cmd);
  if (mag <= DEADBAND) return 0;
  float v = V_MAX_CM_S * (mag - DEADBAND) / (255.0 - DEADBAND);
  return (cmd > 0) ? v : -v;
}

void updateOdometry() {
  unsigned long now = millis();
  if (now == lastOdoMs) return;

  float dt = (float)(now - lastOdoMs);   // ms
  float a = dt / TAU_MS;
  if (a > 1.0) a = 1.0;

  vLeft  += (targetSpeed(cmdLeft)  - vLeft)  * a;
  vRight += (targetSpeed(cmdRight) - vRight) * a;
  distanceCm += (vLeft + vRight) / 2.0 * dt / 1000.0;

  // Time: starts at the first movement, stops counting after a 1 s stop
  bool driving = (cmdLeft != 0 || cmdRight != 0) || pausing;   // CHANGED: the planned pause counts as running
  if (driving) {
    if (!started) {
      started = true;
      startMs = lastOdoMs;
    }
    if (frozen) {
      frozen = false;
      startMs += now - freezeAt;   // leave out the time spent stopped
    }
    stopSince = 0;
  } else if (started && !frozen) {
    if (stopSince == 0) {
      stopSince = lastOdoMs;
    } else if (now - stopSince >= FREEZE_AFTER_STOP_MS) {
      frozen = true;
      freezeAt = stopSince;
      frozenElapsed = stopSince - startMs;
    }
  }

  lastOdoMs = now;
}

unsigned long elapsedMs() {
  if (!started) return 0;
  if (frozen) return frozenElapsed;
  return millis() - startMs;
}

void showLCD() {
  lcd.setCursor(0, 0);
  lcd.print("Time: ");
  lcd.print(elapsedMs() / 1000.0, 1);
  lcd.print(" s      ");

  lcd.setCursor(0, 1);
  lcd.print("Dist: ");
  lcd.print(distanceCm, 1);
  lcd.print(" cm     ");
}

// =============================================
// DRIVING
// =============================================

// Majority reading of a pin over 50 samples
int readStable(int pin) {
  int highCount = 0;
  for (int i = 0; i < 50; i++) {
    if (digitalRead(pin) == HIGH) highCount++;
    delay(2);
  }
  return (highCount >= 25) ? HIGH : LOW;
}

// speed > 0 forward, speed < 0 backward, 0 stopped
void setRight(int speed) {
  cmdRight = speed;
  if (speed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    speed = -speed;
  }
  analogWrite(ENA, speed);
}

void setLeft(int speed) {
  cmdLeft = speed;
  if (speed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    speed = -speed;
  }
  analogWrite(ENB, speed);
}

// Kick-start: a short burst so the wheels start from a standstill,
// then the slow forward speed takes over.
const int KICK_SPEED = 150;
const unsigned long KICK_MS = 80;
bool moving = false;

void forward() {
  if (!moving) {
    setRight(KICK_SPEED);
    setLeft(KICK_SPEED);
    delay(KICK_MS);
    updateOdometry();   // count the kick burst at the kick speed
    moving = true;
  }
  setRight(M1_Speed);
  setLeft(M2_Speed);
}

void pivotLeft() {
  moving = true;   // wheels are already turning, no kick needed afterwards
  setLeft(-LeftRotationSpeed);
  setRight(RightRotationSpeed);
}

void pivotRight() {
  moving = true;   // wheels are already turning, no kick needed afterwards
  setRight(-RightRotationSpeed);
  setLeft(LeftRotationSpeed);
}

void Stop() {
  moving = false;  // next forward() will kick-start again
  cmdLeft = 0;
  cmdRight = 0;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =============================================
// PLANNED STOP: drive 80 cm, stop for 3 s, then keep driving
// =============================================
const float STOP_AT_CM = 75.3;                // CHANGED: distance estimate that triggers the stop (was 130)
const unsigned long PAUSE_MS = 3000;          // CHANGED: how long the car stays stopped (was 2000)
const bool REPEAT_EVERY_130CM = false;        // true = stop again every STOP_AT_CM (name kept from the old version)

float nextStopCm = STOP_AT_CM;
// (pausing is declared near the top of the file)
bool pauseFinished = false;
unsigned long pauseStart = 0;

// =============================================
// FINISH BAR: both sensors black for long enough, far enough along
// =============================================
const unsigned long FINISH_HOLD_MS = 150;     // NEW: both sensors must stay black this long to count as the finish
const float MIN_FINISH_CM = 150.0;            // NEW: finish only counts after this estimated distance (track length minus ~30 cm)
unsigned long bothDarkSince = 0;              // NEW: when both sensors first went black (0 = not both black)

void setup() {
  Serial.begin(9600);

  pinMode(SENSOR_RIGHT, INPUT);
  pinMode(SENSOR_LEFT, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  Stop();

  pinMode(LCD_BACKLIGHT, OUTPUT);
  digitalWrite(LCD_BACKLIGHT, HIGH);
  lcd.begin(16, 2);
  lcd.print("Keep LEDs LIT");
  lcd.setCursor(0, 1);
  lcd.print("Calibrating...");

  Serial.println("Keep BOTH sensor LEDs LIT for 3 seconds...");
  delay(3000);

  litLeft  = readStable(SENSOR_LEFT);
  litRight = readStable(SENSOR_RIGHT);

  Serial.print("LED lit level -> LEFT: ");
  Serial.print(litLeft ? "HIGH" : "LOW");
  Serial.print("  RIGHT: ");
  Serial.println(litRight ? "HIGH" : "LOW");

  lcd.clear();
  lastOdoMs = millis();
}

void loop() {
  // Update the estimate with the command that was active until now
  updateOdometry();

  int leftPin  = digitalRead(SENSOR_LEFT);
  int rightPin = digitalRead(SENSOR_RIGHT);

  bool leftLit  = (leftPin  == litLeft)  != INVERT_LEFT;
  bool rightLit = (rightPin == litRight) != INVERT_RIGHT;

  // Reached the planned distance: start the pause
  if (!pausing && !pauseFinished && distanceCm >= nextStopCm) {
    pausing = true;
    pauseStart = millis();
    Stop();
  }

  if (pausing) {
    // Stay stopped for PAUSE_MS, then carry on with normal line following.
    // The timer keeps counting because updateOdometry() treats pausing as running.
    Stop();
    if (millis() - pauseStart >= PAUSE_MS) {
      pausing = false;
      if (REPEAT_EVERY_130CM) {
        nextStopCm += STOP_AT_CM;
      } else {
        pauseFinished = true;
      }
    }
  } else if (leftLit && rightLit) {
    bothDarkSince = 0;                        // NEW: both on white, normal driving
    forward();
  } else if (!leftLit && rightLit) {
    bothDarkSince = 0;                        // NEW
    pivotLeft();
  } else if (leftLit && !rightLit) {
    bothDarkSince = 0;                        // NEW
    pivotRight();
  } else {                                    // NEW: both black, so corner or finish bar?
    if (bothDarkSince == 0) bothDarkSince = millis();   // note when it started
    if (millis() - bothDarkSince >= FINISH_HOLD_MS && distanceCm >= MIN_FINISH_CM) {
      Stop();                                 // held long enough and far enough along: finish
    } else {
      setRight(M1_Speed);                     // otherwise creep forward (no kick) until one sensor clears
      setLeft(M2_Speed);
    }
  }

  // LCD refresh every 250 ms
  if (millis() - lastLCD >= 250) {
    lastLCD = millis();
    showLCD();
  }

  // Debug output every 300 ms
  if (millis() - lastPrint >= 300) {
    lastPrint = millis();
    Serial.print("LEFT ");
    Serial.print(leftLit ? "LIT" : "NOT lit");
    Serial.print(" | RIGHT ");
    Serial.println(rightLit ? "LIT" : "NOT lit");
  }

  delay(10);
}
