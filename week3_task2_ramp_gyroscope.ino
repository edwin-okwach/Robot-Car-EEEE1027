// Task: drive up the ramp, stop at the top for 4 s (LCD shows ramp angle),
// spin 360 degrees on the spot (gyro), then stop completely.
//
// CHANGES in this version (crest fix):
//  1. Full power (RAMP_SPEED) once the car is on the ramp.
//  2. "Top" now means the car is truly LEVEL (TOP_LEVEL_DEG), not "tilt fell to half".
//     While the car bridges slope + platform its tilt is about half the ramp angle,
//     which used to be mistaken for the top, so it braked on the lip.
//  3. After level is confirmed it keeps driving CLEAR_MS so the rear wheels clear the lip.
//
// MPU-6050: VCC/GND, SDA -> A4, SCL -> A5.
// AT POWER-UP: keep the car STILL and LEVEL for about 2 seconds (zeroes tilt and gyro).

#include <LiquidCrystal.h>
#include <Wire.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // LCD keypad shield
const int LCD_BACKLIGHT = 10;

// Right motors (channel A) and left motors (channel B), same pins as the tests
const int ENA = 3,  IN1 = 2,  IN2 = A1;    // right
const int ENB = 11, IN3 = A2, IN4 = A3;    // left

// ---- Speeds (0-255) ----
const int CLIMB_SPEED = 220;               // flat ground before the ramp
const int RAMP_SPEED = 230;                // on the ramp (was 255: too fast, it flew past the platform)
const int CREST_SPEED = 190;               // once the nose starts coming down at the top (slower = stops where intended)
const int KICK_SPEED = 150;                // short burst to get the wheels moving
const unsigned long KICK_MS = 80;
const int ROTATE_SPEED = 200;              // spin speed (same as the Step 5 test)
const bool ROTATE_CLOCKWISE = true;

// ---- Timings and limits ----
const unsigned long PAUSE_MS = 4000;             // stop time at the top
const unsigned long MAX_CLIMB_MS = 6000;         // HARD LIMIT: time from start to the top, measured + 30%.
                                                 // When reached the car treats it as the top, stops, pauses and spins,
                                                 // even if the tilt sensor never saw the ramp.
const float ROTATE_TARGET_DEG = 360.0;
const float STOP_EARLY_DEG = 15.0;               // stops at 345 deg, as in the test. Raise if it overshoots 360, lower if short
const unsigned long ROTATE_TIMEOUT_MS = 6000;    // set to your measured spin time + 20%

// ---- MPU-6050 ----
const int MPU_ADDR = 0x68;
const int FORWARD_AXIS = 0;                      // chip axis pointing to the front: 0 = X, 1 = Y (from Step 3)
const bool INVERT_ANGLE = false;                 // set true if angle is NEGATIVE with the nose up
const float FILTER = 0.1;                        // smaller = smoother tilt
const float GYRO_LSB_PER_DPS = 32.8;             // +-1000 deg/s range

// ---- Ramp detection ----
const float RAMP_MIN_DEG = 4.0;                  // tilt above this = on the ramp
const unsigned long RAMP_CONFIRM_MS = 150;       // must hold this long
const float CREST_FRACTION = 0.75;               // crest = tilt falls below this x ramp angle...
const unsigned long CREST_CONFIRM_MS = 80;       // ...and stays there this long
const unsigned long CREST_DRIVE_MS = 500;        // THEN drive this long and stop (TUNE THIS: see notes). Stops sooner if level is seen
const float FAST_FILTER = 0.35;                  // quick tilt, for catching the top
const float SLOW_FILTER = 0.03;                  // very smooth tilt, for measuring the ramp angle
const float TOP_DROP_FRACTION_UNUSED = 0.5;             // crest reached when tilt < this x average ramp angle (the trigger that worked before)
const float TOP_LEVEL_DEG = 3.0;                 // ...or when the car is level (whichever happens first)
const unsigned long TOP_CONFIRM_MS = 60;         // level must hold this long (short = reacts quickly)
const unsigned long CLEAR_MS = 100;              // small extra roll after level is seen (level = both axles are on the platform)

const unsigned long RAMP_MAX_MS = 4000;         // BACKUP: max time on the ramp before it counts as the top.
                                                 // Set to your measured climb time + 30% (so it can never drive past the platform)
const unsigned long GYRO_CHECK_MS = 1000;        // during the spin: if the gyro shows < 20 deg after this long, stop (gyro dead)

// ---- States ----
const byte S_CLIMB = 0, S_PAUSE = 1, S_ROTATE = 2, S_DONE = 3, S_TIMEOUT = 4;
byte state = S_CLIMB;

bool onRamp = false;
bool clearing = false;
unsigned long crestSince = 0, crestStart = 0, onRampSince = 0, aboveSince = 0, topSince = 0, clearStart = 0, pauseStart = 0, rotateStart = 0, runStart = 0, lastLCD = 0;

float angleOffset = 0, angleNow = 0;
float angleFast = 0, angleSlow = 0, peakSlow = 0;   // quick tilt, smooth tilt, best smooth tilt on the ramp
bool crest = false;
float rampSum = 0, rampAngle = 0;
unsigned long rampCount = 0;

float biasX = 0, biasY = 0, biasZ = 0;           // gyro zero per axis
float yawX = 0, yawY = 0, yawZ = 0, yaw = 0;     // turned angle (degrees)
unsigned long lastGyroUs = 0;

// ---------- MPU-6050 reads ----------
bool readRawAngle(float &deg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                                  // accelerometer registers
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t x = (Wire.read() << 8) | Wire.read();
  int16_t y = (Wire.read() << 8) | Wire.read();
  int16_t z = (Wire.read() << 8) | Wire.read();
  float ax = x / 16384.0, ay = y / 16384.0, az = z / 16384.0;
  float fwd   = (FORWARD_AXIS == 0) ? ax : ay;
  float other = (FORWARD_AXIS == 0) ? sqrt(ay * ay + az * az) : sqrt(ax * ax + az * az);
  deg = atan2(fwd, other) * 180.0 / PI;
  if (INVERT_ANGLE) deg = -deg;
  return true;
}

bool readGyroXYZ(float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);                                  // gyro registers
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  gx = (int16_t)((Wire.read() << 8) | Wire.read()) / GYRO_LSB_PER_DPS;
  gy = (int16_t)((Wire.read() << 8) | Wire.read()) / GYRO_LSB_PER_DPS;
  gz = (int16_t)((Wire.read() << 8) | Wire.read()) / GYRO_LSB_PER_DPS;
  return true;
}

// Re-sends wake-up + gyro range. Harmless if already set, and recovers the chip if a
// battery voltage dip (full-power motors) reset it. Called after the climb and before the spin.
void initMPU() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0);    Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x10); Wire.endTransmission();
}

// ---------- Motors ----------
void setRight(int s) {                               // + forward, - backward
  digitalWrite(IN1, s >= 0); digitalWrite(IN2, s < 0);
  analogWrite(ENA, abs(s));
}
void setLeft(int s) {
  digitalWrite(IN3, s >= 0); digitalWrite(IN4, s < 0);
  analogWrite(ENB, abs(s));
}

bool moving = false;
int failCount = 0;                                   // consecutive failed tilt reads
void driveForward(int speed) {
  if (!moving) {                                     // kick from standstill
    setRight(KICK_SPEED); setLeft(KICK_SPEED);
    delay(KICK_MS);
    moving = true;
  }
  setRight(speed); setLeft(speed);
}

void Stop() {
  moving = false;
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void brake() {                                       // both inputs low + enable high = quick stop
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 255); analogWrite(ENB, 255);
  delay(150);
  Stop();
}

// ---------- LCD ----------
void showLCD() {
  lcd.setCursor(0, 0);
  if (state == S_PAUSE || state == S_DONE) {
    lcd.print("Ramp angle:     ");
    lcd.setCursor(0, 1);
    lcd.print(rampAngle, 1); lcd.print((char)223); lcd.print("           ");
  } else if (state == S_ROTATE) {
    lcd.print("Rotating...     ");
    lcd.setCursor(0, 1);
    lcd.print(fabs(yaw), 0); lcd.print((char)223); lcd.print("           ");
  } else {
    lcd.print("Now:  "); lcd.print(angleNow, 1); lcd.print((char)223); lcd.print("      ");
    lcd.setCursor(0, 1);
    if (state == S_TIMEOUT) lcd.print("Timeout stop    ");
    else {
      lcd.print("Ramp: ");
      if (rampCount == 0) lcd.print("--"); else { lcd.print(rampAngle, 1); lcd.print((char)223); }
      lcd.print("      ");
      lcd.setCursor(13, 1); lcd.print(onRamp ? "ON " : "off");   // "ON" = ramp detected
    }
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);
  Serial.println("BOOT");                            // more than one BOOT = board resetting

  int p[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int i = 0; i < 6; i++) pinMode(p[i], OUTPUT);
  Stop();

  pinMode(LCD_BACKLIGHT, OUTPUT); digitalWrite(LCD_BACKLIGHT, HIGH);
  lcd.begin(16, 2);

  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);                   // stops a stuck I2C read from freezing the program
#endif
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0);    // wake up
  if (Wire.endTransmission() != 0) {
    lcd.print("MPU-6050 error"); lcd.setCursor(0, 1); lcd.print("check A4 / A5");
    while (true) {}                                  // never drive without the sensor
  }
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x10); // gyro +-1000 deg/s
  Wire.endTransmission();

  lcd.print("Keep car LEVEL"); lcd.setCursor(0, 1); lcd.print("Zeroing sensor..");
  delay(500);

  float sa = 0, sx = 0, sy = 0, sz = 0; int na = 0, ng = 0;
  for (int i = 0; i < 100; i++) {                    // average 100 readings while still
    float a, gx, gy, gz;
    if (readRawAngle(a)) { sa += a; na++; }
    if (readGyroXYZ(gx, gy, gz)) { sx += gx; sy += gy; sz += gz; ng++; }
    delay(10);
  }
  if (na < 80 || ng < 80) {                          // I2C unreliable at start-up
    lcd.clear(); lcd.print("MPU unreliable"); lcd.setCursor(0, 1); lcd.print(na); lcd.print("/100 good");
    while (true) {}
  }
  if (na > 0) angleOffset = sa / na;
  if (ng > 0) { biasX = sx / ng; biasY = sy / ng; biasZ = sz / ng; }

  lcd.clear();
  runStart = millis();
}

// ---------- Main loop ----------
void loop() {
  float raw;
  if (readRawAngle(raw)) {
    float a = raw - angleOffset;
    angleNow  += FILTER * (a - angleNow);
    angleFast += FAST_FILTER * (a - angleFast);
    angleSlow += SLOW_FILTER * (a - angleSlow);
    failCount = 0;
  } else if (state == S_CLIMB && ++failCount > 25) {   // sensor lost while driving: stop, never drive blind
    brake();
    lcd.clear(); lcd.print("MPU read error"); lcd.setCursor(0, 1); lcd.print("Check wiring");
    while (true) {}
  }

  if (state == S_CLIMB) {
    // average tilt while on the ramp (stops updating once we are clearing the lip)
    // ramp angle = highest value of the very smooth tilt while climbing (the old average was dragged down
    // by the start and the crest, which is why it read about 8 instead of 10+)
    if (onRamp && !crest && !clearing && angleSlow > peakSlow) {
      peakSlow = angleSlow; rampAngle = peakSlow; rampCount = 1;
    }

    if (!onRamp) {                                   // wait until the climb has really started
      if (angleNow > RAMP_MIN_DEG) {
        if (aboveSince == 0) aboveSince = millis();
        if (millis() - aboveSince >= RAMP_CONFIRM_MS) { onRamp = true; onRampSince = millis(); }
      } else aboveSince = 0;
    } else if (!clearing) {                          // top = car is truly level again
      // 1) crest = nose coming down (this is a sharp, reliable event, unlike "level", which the
      //    accelerometer can't read while the car is still speeding up on the platform)
      if (!crest) {
        if (peakSlow > 6.0 && angleNow < peakSlow * CREST_FRACTION) {
          if (crestSince == 0) crestSince = millis();
          if (millis() - crestSince >= CREST_CONFIRM_MS) { crest = true; crestStart = millis(); }
        } else crestSince = 0;
      }
      // 2) stop a fixed time after the crest, at the slower crest speed
      if (crest && millis() - crestStart >= CREST_DRIVE_MS) { clearing = true; clearStart = millis(); }

      if (crest && fabs(angleFast) < TOP_LEVEL_DEG) {   // after the crest, level = the whole car is on the platform (stop earlier)
        if (topSince == 0) topSince = millis();
        if (millis() - topSince >= TOP_CONFIRM_MS) {
          clearing = true;                           // level confirmed: keep going so the rear wheels clear the lip
          clearStart = millis();
        }
      } else topSince = 0;

      // backup: on the ramp too long = we must be at the top, even if the sensor missed the crest
      if (!clearing && millis() - onRampSince >= RAMP_MAX_MS) {
        clearing = true;
        clearStart = millis();
      }
    }

    // after the extra push, stop on the platform
    if (clearing && millis() - clearStart >= CLEAR_MS) {
      brake();
      initMPU();                                     // make sure the sensor is awake and in the right range
      pauseStart = millis();
      state = S_PAUSE;
    }

    if (state == S_CLIMB && !clearing && millis() - runStart >= MAX_CLIMB_MS) {   // hard limit: assume we are at the top
      clearing = true;
      clearStart = millis();
    }
    if (state == S_CLIMB) driveForward(onRamp ? (crest ? CREST_SPEED : RAMP_SPEED) : CLIMB_SPEED);

  } else if (state == S_PAUSE) {
    Stop();
    if (millis() - pauseStart >= PAUSE_MS) {         // 4 s done: start the spin
      initMPU();
      delay(5);
      yawX = yawY = yawZ = yaw = 0;
      lastGyroUs = micros();
      rotateStart = millis();
      state = S_ROTATE;
      if (ROTATE_CLOCKWISE) { setRight(-ROTATE_SPEED); setLeft(ROTATE_SPEED); }
      else                  { setRight(ROTATE_SPEED);  setLeft(-ROTATE_SPEED); }
    }

  } else if (state == S_ROTATE) {
    float gx, gy, gz;
    if (readGyroXYZ(gx, gy, gz)) {
      unsigned long nowUs = micros();
      float dt = (nowUs - lastGyroUs) / 1000000.0;
      lastGyroUs = nowUs;
      yawX += (gx - biasX) * dt;
      yawY += (gy - biasY) * dt;
      yawZ += (gz - biasZ) * dt;
      yaw = yawZ;                                    // use whichever axis turned most
      if (fabs(yawX) > fabs(yaw)) yaw = yawX;
      if (fabs(yawY) > fabs(yaw)) yaw = yawY;
    }
    if (millis() - rotateStart >= GYRO_CHECK_MS && fabs(yaw) < 20.0) {   // spinning but gyro shows nothing
      brake();
      state = S_DONE;
      lcd.clear(); lcd.print("Gyro not moving"); lcd.setCursor(0, 1); lcd.print("Check MPU power");
      while (true) {}
    }
    if (fabs(yaw) >= ROTATE_TARGET_DEG - STOP_EARLY_DEG ||
        millis() - rotateStart >= ROTATE_TIMEOUT_MS) {
      brake();
      state = S_DONE;                                // stop completely
    }

  } else {
    Stop();                                          // done or timeout: stay stopped
  }

  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    showLCD();
    Serial.print("angle "); Serial.print(angleNow, 1);
    Serial.print("  ramp "); Serial.print(rampAngle, 1);
    Serial.print("  fast "); Serial.print(angleFast, 1);
    Serial.print("  crest "); Serial.print(crest);
    Serial.print("  yaw ");  Serial.print(yaw, 1);
    Serial.print("  state "); Serial.println(state);
  }

  delay(state == S_ROTATE ? 2 : 10);
}
