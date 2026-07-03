# Intelligent Robot Studio

**Fulbright University Vietnam | ENG202 | Group 3**

A line-following robot that avoids obstacles, detects and responds to traffic signs, and navigates to a fixed goal using polar-coordinate control. Built on Arduino Mega with an OpenMV camera and HC-SR04 ultrasonic sensor.

## Features

- **Line following** — PID controller keeps the robot centered on a black line using 5 IR sensors
- **Obstacle avoidance** — ultrasonic sensor detects obstacles and executes an S-curve maneuver to go around them
- **Traffic sign detection** — OpenMV camera identifies Stop, Turn Left, Turn Right, and Turn Around signs
- **Goal navigation** — polar-coordinate control law drives the robot to a fixed goal once the line ends

## How It Works

### Line Following (PID)

Reads 5 IR sensors (`1` = white, `0` = black) and maps them to an error value:

| Sensor pattern | Error |
|---|---|
| Line far left (S1/S2 active) | −4 |
| Line left (S2 active) | −4 |
| Line slight left (S2+S3) | −2 |
| Line center (S3 active) | 0 |
| Line slight right (S3+S4) | +2 |
| Line right (S4 active) | +4 |
| Line far right (S4/S5 active) | +4 |

Motor speeds are clamped to [120, 255] PWM.

### Obstacle Avoidance

When an obstacle is detected within 20 cm, the robot executes an S-curve maneuver to go around it and re-acquire the line:

1. Stop
2. Spin right ~90°
3. Drive forward past the obstacle width
4. Spin left ~90°
5. Drive forward past the obstacle length
6. Spin left ~90°
7. Drive forward to re-approach the line
8. Spin right ~90° to straighten up

### Traffic Sign Response

The OpenMV camera sends a character over UART (Serial2) when a sign is detected:

| Character | Sign | Action |
|---|---|---|
| `S` | Stop | Stop for 3 s then resume |
| `L` | Turn Left | Spin left ~90° |
| `R` | Turn Right | Spin right ~90° |
| `U` | Turn Around | Spin right ~180° |

### Goal Navigation

When all 5 sensors read white (end of line), the robot switches to polar-coordinate control to drive to a fixed goal `(x=2.4 m, y=0.77 m)`:

- `v = γ · cos(α) · ρ`
- `ω = λ·α + γ·cos(α)·sin(α)·(α + h·φ)/α`

with `γ=3`, `λ=6`, `h=1`, wheel radius `r=43 mm`, wheel separation `d=0.17 m`.

## Hardware

| Component | Details |
|---|---|
| Microcontroller | Arduino Mega 2560 |
| Motor driver | L298N (dual H-bridge) |
| IR sensors | 5× digital IR line sensors |
| Encoders | 2× quadrature encoders (left & right) |
| Motors | 2× DC motors with encoders |
| Ultrasonic sensor | HC-SR04 |
| Camera | OpenMV (UART output) |

## Pin Wiring

### Motors
| Signal | Pin |
|---|---|
| Left enable (PWM) | 5 |
| Left IN1 | 22 |
| Left IN2 | 24 |
| Right enable (PWM) | 4 |
| Right IN1 | 26 |
| Right IN2 | 28 |

### IR Sensors (left to right)
| Sensor | Pin |
|---|---|
| S1 (leftmost) | 8 |
| S2 | 9 |
| S3 (center) | 10 |
| S4 | 11 |
| S5 (rightmost) | 12 |

### Encoders
| Signal | Pin |
|---|---|
| Right encoder A | 18 (INT5) |
| Right encoder B | 19 (INT4) |
| Left encoder A | 2 (INT0) |
| Left encoder B | 3 (INT1) |

### HC-SR04 Ultrasonic
| Signal | Pin |
|---|---|
| TRIG | 30 |
| ECHO | 31 |

### OpenMV Camera (Serial2)
| Signal | Pin |
|---|---|
| RX2 | 17 |
| TX2 | 16 |

## PID Parameters

| Parameter | Value |
|---|---|
| Base speed | 120 PWM |
| Kp | 30 |
| Ki | 0 |
| Kd | 0.5 |

## Getting Started

1. Open `Sourcecode.ino` in the Arduino IDE.
2. Select **Board**: Arduino Mega 2560.
3. Select the correct **Port**.
4. Click **Upload**.
