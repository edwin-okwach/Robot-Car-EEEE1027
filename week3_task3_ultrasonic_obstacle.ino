#include <LiquidCrystal.h>                       // library for the 16x2 LCD

// LCD keypad shield: RS, E, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);             // create the LCD object with the shield's pins

// ---- L298 motor driver pins (same as before) ----
const int ENB = 11;                              // right side speed (PWM)
const int IN3 = A4;                              // right side direction pin 1
const int IN4 = A5;                              // right side direction pin 2
const int ENA = 3;                               // left side speed (PWM)
Serial Plotter

const int IN1 = A2;                              // left side direction pin 1
const int IN2 = A3;                              // left side direction pin 2

// ---- Ultrasonic sensor pins ----
const int TRIG_PIN = 12;                         // NEW: trigger pin (D12, freed because veroboards are unused)
const int ECHO_PIN = 13;                         // NEW: echo pin (D13)

// ---- Speeds (0-255) ----
const int MOTOR_SPEED = 110;                     // driving speed
const int KICK_SPEED = 200;                      // short burst to get the wheels moving
const unsigned long KICK_MS = 40;                // how long the kick lasts in ms
const int TRIM_A = 0;                           // extra speed for the slower left side (tune in steps of 5)
const int TRIM_B = 0;                            // extra speed for the right side
const bool FLIP_A = false;                       // set true if the left side spins backward
const bool FLIP_B = false;                       // set true if the right side spins backward

// ---- Obstacle settings ----
const float STOP_CM   = 20.0;                    // NEW: stop when an object is closer than this (raise it if the car coasts into the object)
const float RESUME_CM = 28.0;                    // NEW: drive on only when the way is clear beyond this
const int   STOP_CONFIRM = 2;                    // NEW: readings in a row below STOP_CM needed to stop
const int   GO_CONFIRM   = 3;                    // NEW: readings in a row above RESUME_CM needed to resume
const unsigned long PING_INTERVAL_MS = 60;       // NEW: time between distance measurements
const unsigned long ECHO_TIMEOUT_US = 25000;     // NEW: give up waiting for an echo after 25 ms (about 4 m)
const unsigned long BRAKE_MS = 100;              // NEW: how long to actively brake when stopping

// ---- Buttons and states ----
enum Button { NONE, RIGHT, UP, DOWN, LEFT, SELECT }; // the shield's buttons
enum State { IDLE, RUNNING, PAUSED };            // CHANGED: simpler states (no countdown or finish line)
State = IDLE;                              // start waiting for SELECT
Button lastButton = NONE;                        // previous button, used to detect a new press

// ---- Obstacle tracking ----
bool blocked = false;                            // NEW: true while the car is stopped for an object
int stopCount = 0;                               // NEW: consecutive "object close" readings
int goCount = 0;                                 // NEW: consecutive "path clear" readings
float objDist = 999;                             // NEW: latest measured distance in cm
unsigned long lastPing = 0;                      // NEW: time of the last measurement
unsigned long lastDisplayDraw = 0;               // time of the last display refresh

// ---------- Ultrasonic measurement ----------

float readDistanceCm() {                         // NEW: returns distance to the nearest object in cm
  digitalWrite(TRIG_PIN, LOW);                   // make sure the trigger starts low
  delayMicroseconds(2);                          // settle for 2 microseconds
  digitalWrite(TRIG_PIN, HIGH);                  // start the 10 microsecond trigger pulse
  delayMicroseconds(10);                         // hold it for 10 microseconds
  digitalWrite(TRIG_PIN, LOW);                   // end the pulse; the sensor now sends its ping
  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US); // time the echo (0 if none arrives)
  if (us == 0) return 999;                       // no echo = nothing in range, treat as clear
  return us * 0.0343 / 2.0;                      // sound travels 0.0343 cm/us; halve it for the round trip
}

// ---------- Motor control ----------

void setMotorSide(int a, int b, int en, int speed, bool flip) { // drive one side of the L298
  speed = constrain(speed, -255, 255);           // keep speed within range
  bool fwd = (speed >= 0) != flip;               // forward unless the flip setting reverses it
  digitalWrite(a, fwd ? HIGH : LOW);             // direction pin 1
  digitalWrite(b, fwd ? LOW : HIGH);             // direction pin 2 (opposite of pin 1)
  analogWrite(en, abs(speed));                   // PWM speed from the size of the value
}

int withTrim(int speed, int trim) {              // add the drift correction
  return (speed > 0) ? speed + trim : speed;     // only when going forward
}

void drive(int speedA, int speedB) {             // drive both sides: A = left, B = right
  setMotorSide(IN1, IN2, ENA, withTrim(speedA, TRIM_A), FLIP_A); // left side
  setMotorSide(IN3, IN4, ENB, withTrim(speedB, TRIM_B), FLIP_B); // right side
}

void driveForward() {                            // start moving forward
  drive(KICK_SPEED, KICK_SPEED);                 // brief burst to overcome friction
  delay(KICK_MS);                                // hold the burst
  drive(MOTOR_SPEED, MOTOR_SPEED);               // drop to normal speed
}

void stopMotors() {                              // cut power to everything
  analogWrite(ENA, 0);                           // left speed to zero
  analogWrite(ENB, 0);                           // right speed to zero
  digitalWrite(IN1, LOW);                        // all direction pins low = motors off
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void brakeStop() {                               // NEW: stop quickly instead of coasting
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH); // both left inputs HIGH = left motors brake
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH); // both right inputs HIGH = right motors brake
  analogWrite(ENA, 255);                         // enable fully so the brake is applied
  analogWrite(ENB, 255);                         // same for the right side
  delay(BRAKE_MS);                               // hold the brake briefly
  stopMotors();                                  // then release everything
}

// ---------- Buttons ----------

Button readButton() {                            // decode the shield's buttons from A0
  int val = analogRead(A0);                      // read the button ladder voltage
  if (val < 50)  return RIGHT;                   // near 0 = RIGHT
  if (val < 250) return UP;                      // low = UP
  if (val < 450) return DOWN;                    // mid-low = DOWN
  if (val < 650) return LEFT;                    // mid = LEFT
  if (val < 850) return SELECT;                  // mid-high = SELECT
  return NONE;                                   // near 1023 = nothing pressed
}

// ---------- Display ----------

void showStatus(const char* msg) {               // NEW: show a message on the bottom row
  lcd.setCursor(0, 1);                           // start of bottom row
  lcd.print("                ");                 // clear the row
  lcd.setCursor(0, 1);                           // back to the start
  lcd.print(msg);                                // print the message
}

void showObject() {                              // NEW: show the object distance on the top row
  lcd.setCursor(0, 0);                           // top-left corner
  lcd.print("Obj:");                             // label
  if (objDist >= 400) lcd.print(" clear    ");   // out of range means clear
  else {                                         // otherwise show the number
    lcd.print(objDist, 0);                       // distance with no decimals
    lcd.print(" cm     ");                       // unit plus spaces to wipe old digits
  }
}

// ---------- Setup ----------

void setup() {                                   // runs once at power-up or reset
  pinMode(ENA, OUTPUT);                          // motor pins are outputs
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();                                  // make sure the motors start off

  pinMode(TRIG_PIN, OUTPUT);                     // NEW: trigger is an output
  pinMode(ECHO_PIN, INPUT);                      // NEW: echo is an input

  lcd.begin(16, 2);                              // start the LCD: 16 columns, 2 rows
  showObject();                                  // show the object distance label
  showStatus("SEL = Start");                     // prompt the user
}

// ---------- Main loop ----------

void loop() {                                    // runs over and over forever
  Button button = readButton();                  // read the buttons
  bool newPress = (button != NONE && lastButton == NONE); // true only on the first pass of a press
  unsigned long now = millis();                  // current time

  // ---- Buttons ----
  if (newPress && button == SELECT) {            // SELECT starts, pauses or resumes
    if (state == RUNNING) {                      // currently running: pause
      stopMotors();                              // stop the car
      state = PAUSED;                            // remember we are paused
      showStatus("PAUSED SEL=Go");               // tell the user
    } else {                                     // idle or paused: start
      state = RUNNING;                           // go to running
      blocked = false;                           // assume the path is clear
      stopCount = 0;                             // clear the object counters
      goCount = 0;
      driveForward();                            // start moving
      showStatus("DRIVING");                     // tell the user
    }
  }

  // ---- Measure distance and react ----
  if (now - lastPing >= PING_INTERVAL_MS) {      // time for a new measurement?
    lastPing = now;                              // record the time
    objDist = readDistanceCm();                  // measure the distance to the nearest object

    if (state == RUNNING) {                      // only react while running
      if (objDist < STOP_CM) {                   // object is close
        stopCount++;                             // count it
        goCount = 0;                             // reset the clear counter
      } else if (objDist > RESUME_CM) {          // path is clear
        goCount++;                               // count it
        stopCount = 0;                           // reset the close counter
      }                                          // between the two limits: keep both counters (hysteresis)

      if (!blocked && stopCount >= STOP_CONFIRM) { // confirmed object ahead
        blocked = true;                          // remember we are stopped for an object
        brakeStop();                             // brake and stop
        showStatus("OBJECT! STOPPED");           // tell the user
      } else if (blocked && goCount >= GO_CONFIRM) { // object gone for long enough
        blocked = false;                         // no longer blocked
        driveForward();                          // continue driving
        showStatus("DRIVING");                   // tell the user
      }
    }
  }

  // ---- Refresh the display (slow, so it doesn't delay the sensor) ----
  if (now - lastDisplayDraw >= 200) {            // every 200 ms
    lastDisplayDraw = now;                       // record the time
    showObject();                                // update the object distance
  }

  lastButton = button;                           // remember the button for edge detection
  delay(2);                                      // short pause
}
