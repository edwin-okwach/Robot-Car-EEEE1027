#include <LiquidCrystal.h>                       // library for the 16x2 LCD
#include <SoftwareSerial.h>                      // lets us use D12/D13 as a serial port for the HC-05

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);             // LCD keypad shield pins

// ---- L298 motor driver pins ----
const int ENB = 11;                              // right side speed (PWM)
const int IN3 = A4;                              // right side direction pin 1
const int IN4 = A5;                              // right side direction pin 2
const int ENA = 3;                               // left side speed (PWM)
const int IN1 = A2;                              // left side direction pin 1
const int IN2 = A3;                              // left side direction pin 2

// ---- HC-05 Bluetooth ----
SoftwareSerial bt(12, 13);                       // RX = D12 (HC-05 TXD), TX = D13 (HC-05 RXD via divider)
const long BT_BAUD = 9600;                       // HC-05 default data baud rate

// ---- Speed settings ----
int speedPWM = 150;                              // current speed (0-255), changed by the slider or digits
const int MIN_SPEED = 90;                        // lowest PWM that reliably moves the car
const int KICK_SPEED = 200;                      // short burst to get the wheels moving
const unsigned long KICK_MS = 40;                // length of the burst in ms
const int TRIM_A = 10;                           // extra speed for the slower left side
const int TRIM_B = 10;                            // extra speed for the right side
const bool FLIP_A = false;                       // set true if the left side spins backward
const bool FLIP_B = false;                       // set true if the right side spins backward

// ---- Message handling ----
char buf[24];                                    // holds the message being received
byte bufLen = 0;                                 // how many characters are in buf
unsigned long lastCharMs = 0;                    // when the last character arrived
const unsigned long GAP_MS = 30;                 // silence this long = message finished
char lastRx[13] = "";                            // last message received, shown on the LCD

// ---- Failsafe ----
const unsigned long COMMAND_TIMEOUT_MS = 0;      // 0 = off. Set e.g. 800 to stop if the phone goes silent
unsigned long lastCmdMs = 0;                     // when the last message arrived

// ---- State ----
char currentCmd = 'S';                           // F, B, L, R or S

// ---------- Motor control ----------

void setMotorSide(int a, int b, int en, int speed, bool flip) { // drive one side
  speed = constrain(speed, -255, 255);           // keep speed in range
  bool fwd = (speed >= 0) != flip;               // forward unless flipped
  digitalWrite(a, fwd ? HIGH : LOW);             // direction pin 1
  digitalWrite(b, fwd ? LOW : HIGH);             // direction pin 2
  analogWrite(en, abs(speed));                   // PWM speed
}

int withTrim(int speed, int trim) {              // drift correction
  return (speed > 0) ? speed + trim : speed;     // only when going forward
}

void drive(int a, int b) {                       // A = left, B = right
  setMotorSide(IN1, IN2, ENA, withTrim(a, TRIM_A), FLIP_A);
  setMotorSide(IN3, IN4, ENB, withTrim(b, TRIM_B), FLIP_B);
}

void stopMotors() {                              // everything off
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

void applyCommand(char cmd, bool kick) {         // make the car do a command
  int s = speedPWM;                              // speed for this command
  if (kick && cmd != 'S') {                      // starting from rest: short burst
    if (cmd == 'F') drive(KICK_SPEED, KICK_SPEED);
    else if (cmd == 'B') drive(-KICK_SPEED, -KICK_SPEED);
    else if (cmd == 'L') drive(-KICK_SPEED, KICK_SPEED);
    else if (cmd == 'R') drive(KICK_SPEED, -KICK_SPEED);
    delay(KICK_MS);                              // hold the burst
  }
  switch (cmd) {
    case 'F': drive(s, s); break;                // forward
    case 'B': drive(-s, -s); break;              // backward
    case 'L': drive(-s, s); break;               // pivot left
    case 'R': drive(s, -s); break;               // pivot right
    default:  stopMotors(); break;               // stop
  }
}

// ---------- Display ----------

void showStatus() {                              // show command, speed and last text received
  lcd.setCursor(0, 0);
  switch (currentCmd) {                          // top row: current command
    case 'F': lcd.print("Fwd  "); break;
    case 'B': lcd.print("Back "); break;
    case 'L': lcd.print("Left "); break;
    case 'R': lcd.print("Right"); break;
    default:  lcd.print("Stop "); break;
  }
  lcd.print(" spd:");                            // speed label
  lcd.print(speedPWM);                           // current PWM
  lcd.print("   ");                              // wipe leftovers
  lcd.setCursor(0, 1);                           // bottom row: last message from the phone
  lcd.print("Rx:");
  lcd.print(lastRx);
  lcd.print("            ");                     // wipe leftovers
}

// ---------- Message parsing ----------

void handleMessage(char* s) {                    // interpret one received message
  for (byte i = 0; s[i]; i++) s[i] = tolower(s[i]); // lower case it
  strncpy(lastRx, s, 12); lastRx[12] = 0;        // keep a copy for the LCD
  lastCmdMs = millis();                          // phone is alive

  char* d = s;                                   // look for a digit in the message
  while (*d && !(*d >= '0' && *d <= '9')) d++;   // d now points at the first digit, or the end
  if (*d) {                                      // message has a number: speed setting
    int v = atoi(d);                             // read the number
    if (v >= 1 && v <= 9) v = map(v, 1, 9, MIN_SPEED, 255); // 1-9 = speed level
    speedPWM = constrain(v, MIN_SPEED, 255);     // PWM value, never below the stall limit
    applyCommand(currentCmd, false);             // apply the new speed to the current command
  } else {                                       // no number: a drive command
    char c = s[0];                               // first letter decides
    char cmd = 0;
    if (c == 'f') cmd = 'F';
    else if (c == 'b') cmd = 'B';
    else if (c == 'l') cmd = 'L';
    else if (c == 'r') cmd = 'R';
    else if (c == 's') cmd = 'S';
    if (cmd && cmd != currentCmd) {              // only act on a new command
      bool wasStopped = (currentCmd == 'S');     // starting from rest?
      currentCmd = cmd;                          // remember it
      applyCommand(cmd, wasStopped);             // do it
    }
  }
  showStatus();                                  // update the LCD
}

// ---------- Setup ----------

void setup() {
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);    // motor pins are outputs
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();                                  // start stopped
  bt.begin(BT_BAUD);                             // start the Bluetooth serial port
  lcd.begin(16, 2);                              // start the LCD
  showStatus();                                  // first screen
  lastCmdMs = millis();                          // start the failsafe timer
}

// ---------- Main loop ----------

void loop() {
  while (bt.available() > 0) {                   // read every character that has arrived
    char c = bt.read();
    lastCharMs = millis();                       // note the arrival time
    if (c == '\n' || c == '\r') {                // end of line: message complete
      if (bufLen > 0) { buf[bufLen] = 0; handleMessage(buf); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {       // otherwise add it to the buffer
      buf[bufLen++] = c;
    }
  }

  if (bufLen > 0 && millis() - lastCharMs > GAP_MS) { // no newline, but the phone has gone quiet
    buf[bufLen] = 0;                             // finish the message
    handleMessage(buf);                          // act on it
    bufLen = 0;                                  // empty the buffer
  }

  if (COMMAND_TIMEOUT_MS > 0 && currentCmd != 'S' && millis() - lastCmdMs > COMMAND_TIMEOUT_MS) {
    currentCmd = 'S';                            // phone silent for too long: stop
    stopMotors();
    showStatus();
  }

  delay(2);                                      // short pause
}
