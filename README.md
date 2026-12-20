# Arduino 4WD Obstacle Avoidance Car

An Arduino Uno drives four wheels in two independent pairs. A servo rotates a single ultrasonic sensor to compare the paths on either side before the car turns.

[Arduino sketch](firmware/Rover/Rover.ino) · [Electrical schematic (PDF)](schematic.pdf)

<p align="center">
  <img src="media/side-view.jpg" width="61%" alt="Side view of the assembled car with four TT motors">
  <img src="media/top-view.jpg" width="34%" alt="Top view showing the sensor, Arduino Uno, battery pack and L298N">
</p>

## Demo

| Obstacle course | Bench test |
| :---: | :---: |
| ![Car navigating between obstacles](media/obstacle-course.gif) | ![Car raised on a stand for testing](media/bench-test.gif) |
| [Full video · 15 s](media/obstacle-course.mp4) | [Full video · 11 s](media/bench-test.mp4) |

## How it works

A finite state machine uses `millis()` to schedule sensor scans and motor commands.

1. **Drive and stop.** The car checks ahead every 70 ms. A missing echo or a reading of 35 cm or less stops the motors. Two consecutive readings of at least 40 cm are required to start moving again. The gap prevents repeated starts and stops near the threshold.
2. **Scan both sides.** Two consecutive close readings trigger a sweep to the left (30°) and right (150°). Each side needs two valid readings in up to three attempts. The shorter distance is used to avoid overestimating clearance.
3. **Choose a path.** The sensor returns to center (90°). If neither side has at least 40 cm of confirmed clearance, the car waits and checks ahead again. Otherwise, it pivots toward the clearer side for 500 ms, then stops and rechecks. Ties favor the right.

## Hardware and wiring

| Component | Arduino Uno pins |
| --- | --- |
| SG90 servo | D2: signal |
| HC-SR04 ultrasonic sensor | D3: TRIG, D4: ECHO |
| L298N motor driver | D5: ENA, D6: ENB (PWM) |
| L298N direction inputs | D7–D10: IN1–IN4, respectively |

**Drive:** Two TT motors per side run in parallel. OUT1/OUT2 drive the left pair and OUT3/OUT4 drive the right pair.

**Power:** Two 18650 cells in series power the L298N module. Its 5 V output feeds the Uno’s 5 V rail, shared by the sensor and servo. All modules share ground.


## Limitations

Turns are timed rather than measured. Weight distribution, traction and battery voltage can change the turning angle, so a 90° turn is not guaranteed. Reverse is disabled by default because there is no rear sensor.
