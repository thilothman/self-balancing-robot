# Two-Wheel Self-Balancing Robot

A small two-wheel robot that keeps itself upright. This was my university mini project (December 2024 to March 2025, Uva Wellassa University) and it is the build that taught me PID control before I started the reaction-wheel unicycle for my final year.

It works: it stands on its own two wheels on a flat tiled floor and corrects itself when pushed.

![The robot balancing on a tiled floor](media/balancing-demo-poster.jpg)

## Demo

`media/balancing-demo.mp4` - a test run on a tiled floor.

## How it works

```
MPU-6050 tilt angle (DMP)  ->  Arduino PID loop  ->  L298N motor driver  ->  2 DC motors
```

- The MPU-6050 does the sensor fusion on its own DMP and gives a ready pitch angle over I2C. That keeps the Arduino loop simple and fast.
- A PID controller turns the difference between the measured angle and the balance point into a motor command. The output is limited to +/-150 of the 255 PWM range so the robot does not slam the motors.
- A minimum speed of 30 gets past the motor dead zone: below that the motors buzz and do not turn.
- The balance point (setpoint) is measured at start-up: the code averages the angle for one second with the robot held still, so the robot does not need to be placed at an exact angle.
- A safety cutoff stops the motors if the robot leans more than 45 degrees from its balance point, so it does not drive itself across the floor on its side.
- The left and right motor speed factors (0.9 each) compensate for the two gearboxes not being identical.

## Hardware

| Part | What it does |
| --- | --- |
| Arduino (Uno/Nano class) | Runs the PID loop |
| MPU-6050 | Gyro + accelerometer, DMP pitch angle over I2C |
| L298N-type H-bridge | Drives the two DC gear motors (ENA/ENB PWM, IN1-IN4 direction) |
| 2 x DC gear motor + wheels | Drive |
| Battery pack | Powers motors and Arduino |

Wiring as in the sketch: ENA 11, IN1 7, IN2 6, IN3 5, IN4 4, ENB 10, MPU-6050 on I2C (SDA A4, SCL A5 on an Uno). I2C runs at 400 kHz.

## Two versions of the sketch

- `sketch/Self_Balancing_Robot.ino` - the original sketch, written first and used to get the robot standing. Gains Kp 60, Ki 270, Kd 2.2, fixed setpoint 181, full +/-255 output.
- `sketch/self_balancing_robot_tuned.ino` - the version I settled on after tuning: Kp 20, Ki 140, Kd 0.8, output limited to +/-150, a 2 degree deadband to stop the jitter, a 45 degree safety cutoff, and the setpoint measured at start-up instead of typed in.

Keep the tuned version if you build this; the original is here because it shows where the tuning started.

## Build and run

1. Arduino IDE, install `PID_v1`, `LMotorController`, `I2Cdevlib` (MPU6050) libraries.
2. Open `sketch/self_balancing_robot_tuned.ino`, set the board and port, upload.
3. Hold the robot upright and still at power-on while the setpoint is measured (about a second).
4. Put it on a flat floor. If it drives away in one direction, the setpoint is a little off; if it oscillates, drop Kp or raise Kd.

## What I learned

- Tuning order matters: get Kp to the point where it corrects but does not shake, then add Kd to stop the overshoot, then add Ki only if it leans to one side slowly.
- The dead zone is real. Without the minimum speed the PID output was correct but the motors never moved.
- A start-up setpoint measurement saves a lot of time: I stopped re-flashing the sketch every time I put the robot down at a slightly different angle.

## Repo layout

```
sketch/Self_Balancing_Robot.ino          original sketch
sketch/self_balancing_robot_tuned.ino    tuned version with safety cutoff and auto setpoint
media/balancing-demo.mp4                 test run video
```
