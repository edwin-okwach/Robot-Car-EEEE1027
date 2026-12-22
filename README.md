# Robot car – EEEE1027

Arduino Uno robot car built during the EEEE1027 project weeks (University of Nottingham). This repository holds the sketches used in Project Weeks 1–3.

## Sketches

| Folder | Purpose | Logbook appendix |
|---|---|---|
| `week1_forward_10s` | Drive forward for 10 seconds with a countdown on the LCD | A |
| `week2_line_following` | Line following with IR sensors, wheel encoders and LCD output | B |
| `week3_task1_line_following_80cm` | Task 1: line following with a stop after 80 cm before completing the rest on the track | C |
| `week3_task3_ultrasonic_obstacle` | Task 3: stop for an obstacle detected by the ultrasonic sensor | D |
| `week3_task4_bluetooth_hc05` | Task 4: Bluetooth control with the HC-05 module | E |
| `week3_task2_ramp_gyroscope` | Task 2: climb the ramp, stop, then turn 360° using the MPU-6050 | F |

## Hardware

Arduino Uno, L298N motor driver, DC motors, LCD keypad shield, IR sensor modules, wheel encoders, HC-SR04 ultrasonic sensor, HC-05 Bluetooth module, MPU-6050.

## Libraries

`LiquidCrystal`, `Wire` and `SoftwareSerial` (all included with the Arduino IDE).

## Usage

Open the `.ino` file inside a folder with the Arduino IDE. Each folder name matches its sketch name.
