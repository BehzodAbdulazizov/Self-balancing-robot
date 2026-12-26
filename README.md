# Self-Balancing Robot

A two-wheeled inverted-pendulum robot on Arduino Uno. It stays upright using PID control on the tilt angle, estimated with a complementary filter at 200 Hz.

![The robot balancing on its own](src/robot-demo.gif)

Full videos: [robot balancing](working%20robot%20video.mp4), [first motor test](motors_check.mp4)

![The finished robot](src/06-robot-front.jpg)

## Story

This is my first serious hardware project. I built it in ten days in December 2026.

Most of the parts came from my school's robotics room, after three hours of digging through black bags. I bought toy-car wheels, and they didn't fit the motors. Hot glue failed, then nuts failed, and what finally worked was a 3D-printed adapter that weighs about 2 grams. On the way I burned an ESP32 and found out that some of my motor drivers were already dead.

When it finally stood up on its own, I called my sister, my aunt and everyone at home.

Later I spent two hours soldering a buck converter so the robot could run without its USB cable. It still didn't work. At least my soldering got better.

I loved building it, so I'm going to keep improving it and make more.

## Hardware

- Arduino Uno, MPU6050 (GY-521), L298N driver
- 2 × JGB37-520 motors (24 V, 960 rpm, no encoders), 65 mm wheels
- Lenovo laptop adapter (20 V, 2.25 A) for the motors, USB for the Uno
- 3-tier PVC foam board frame, 3D-printed wheel adapters

## Build photos

**First motor test, December 13.** Uno, L298N and both motors on my desk, before there was a frame.

![Motor test on the desk](src/01-motor-test-bench.jpg)

**Motors.** I soldered the wires to the terminals myself.

![Motors with soldered wires](src/02-soldered-motors.jpg)

**Driver terminals.** I tinned the wire ends before screwing them in.

![Tinned wires in the L298N terminal](src/03-tinned-wires.jpg)

**Uno and L298N.** Six control wires: two PWM and four direction pins.

![Uno wired to the L298N](src/04-uno-and-l298n.jpg)

**Motor power.** An old laptop adapter: 20 V, 2.25 A.

![Laptop adapter label](src/05-laptop-adapter.jpg)

**Finished robot.** Sensor on top, Uno in the middle, L298N at the bottom.

![Side view of the robot](src/07-robot-side.jpg)

**Underside.** The motors are held by zip ties and hot glue.

![Motors under the frame](src/08-underside.jpg)

**The 2-gram part.** The white 3D-printed adapter that finally joined the wheel to the motor shaft.

![3D-printed wheel adapter](src/09-printed-adapter.jpg)

**Two hours of soldering.** The LM2596 buck converter that still doesn't work.

![LM2596 buck converter with soldered wires](src/10-buck-converter.jpg)

## Wiring

| Module | Uno pins |
| --- | --- |
| MPU6050 | SDA → A4, SCL → A5, VCC → 3.3 V |
| L298N, motor A | ENA → D5, IN1 → D7, IN2 → D8 |
| L298N, motor B | ENB → D6, IN3 → D2, IN4 → D3 |

Remove the ENA/ENB jumpers and connect all grounds together.

## Usage

1. Upload `balance_uno.ino`.
2. Power on and hold the robot upright and still for 3 s while it calibrates.
3. Keep it upright: the motors start on their own, and cut off past 35° of tilt.

Tune live in Serial Monitor (115200 baud, no line ending). Values reset on reboot.

| Keys | Parameter | Default |
| --- | --- | --- |
| `q` / `a` | Kp ±1 | 12 |
| `e` / `d` | Ki ±0.5 | 0 |
| `w` / `s` | Kd ±0.1 | 0.6 |
| `r` / `f` | Balance angle ±0.2° | 0 |
| `t` / `g` | Minimum PWM ±5 | 100 |
| `p` | Print current values | |

## Credits

The starting code and PID values were written with the help of Claude (AI). I edited and tuned them on the real robot.

## Next steps

- Get the buck converter working (or replace it) and drop the USB cable
- Add encoder motors and compare PID with LQR
