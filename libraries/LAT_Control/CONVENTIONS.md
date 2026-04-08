# LAT Control — Conventions & Reference

## Coordinate Frame (NED — North-East-Down)

ArduPilot uses NED body frame:

```
        Nose (Forward / +X)
            ^
            |
            |
  Left -----+-----> Right
  (-Y)      |       (+Y)
            |
            v
        (+Z Down)
```

- **X axis**: Forward (nose direction)
- **Y axis**: Right
- **Z axis**: Down

## Rotation Conventions (Right-Hand Rule)

| Axis  | Positive rotation         | Stick direction        |
|-------|---------------------------|------------------------|
| Roll  | Right wing down           | Stick right = +roll    |
| Pitch | Nose up                   | Stick back = +pitch    |
| Yaw   | Nose turns right (CW)     | Stick right = +yaw     |

Positive rotation = right-hand curl around that axis's positive direction.
All angles in **radians** internally. Rates in **rad/s**.

## RC Stick Mapping

| Channel | Stick              | Raw PWM    | get_radio_in() |
|---------|--------------------|------------|----------------|
| 1       | Roll (right stick LR)   | 1000-2000  | 1000-2000      |
| 2       | Pitch (right stick UD)  | 1000-2000  | 1000-2000      |
| 3       | Throttle (left stick UD)| 1000-2000  | 1000-2000      |
| 4       | Yaw (left stick LR)     | 1000-2000  | 1000-2000      |

- 1500 = center (zero input for roll/pitch/yaw)
- 1000 = minimum, 2000 = maximum

## Motor Layout — Quad X

Top-down view, nose pointing up:

```
    Front
  2       0
  CW  ^  CCW
   \  |  /
    \ | /
     \|/
     /|\
    / | \
   /  |  \
  CCW    CW
  1       3
    Rear
```

| Motor | Position     | Index | Angle | Spin Direction |
|-------|-------------|-------|-------|----------------|
| 0     | Front-Right | 0     |  +45  | CCW            |
| 1     | Rear-Left   | 1     | -135  | CCW            |
| 2     | Front-Left  | 2     |  -45  | CW             |
| 3     | Rear-Right  | 3     | +135  | CW             |

Note: Motors 0,1 are CCW pair. Motors 2,3 are CW pair.

## Motor Mixing Matrix (Normalized)

Each motor output = Throttle + Roll*R + Pitch*P + Yaw*Y

| Motor | Roll (R) | Pitch (P) | Yaw (Y) |
|-------|----------|-----------|---------|
| 0     |  -1.0    |  +1.0     |  +1.0   |
| 1     |  +1.0    |  -1.0     |  +1.0   |
| 2     |  +1.0    |  +1.0     |  -1.0   |
| 3     |  -1.0    |  -1.0     |  -1.0   |

Reading the table:
- **+Roll** (right wing down): Left motors (1,2) speed up, Right motors (0,3) slow down
- **+Pitch** (nose up): Front motors (0,2) speed up, Rear motors (1,3) slow down
- **+Yaw** (nose right/CW): CCW motors (0,1) speed up, CW motors (2,3) slow down

Source: `AP_MotorsMatrix.cpp:592-601` (Quad X frame type)

## Yaw Torque Convention

- CCW spinning motor creates CW **reaction torque** on the frame
- To yaw CW (positive yaw): increase CCW motors (0,1), decrease CW motors (2,3)
- This is why yaw_factor is +1 for CCW motors and -1 for CW motors

## Signal Flow

```
RC Sticks (1000-2000 PWM)
    |
    v
Input Shaper --> desired roll/pitch (rad), yaw_rate (rad/s), throttle (0-1)
    |
    v
Attitude Controller --> roll/pitch/yaw corrections (normalized -1 to +1)
    |
    v
Motor Mixer --> per-motor thrust (0 to 1)
    |
    v
PWM Output --> rc_write(motor, pwm)  (1000-2000)
```

## Units Reference

| Quantity          | Unit    | Typical Range          |
|-------------------|---------|------------------------|
| Angles            | radians | -0.61 to +0.61 (±35 deg) |
| Angular rates     | rad/s   | -3.5 to +3.5 (±200 deg/s) |
| Throttle          | 0-1     | 0 = off, 1 = full      |
| PID corrections   | -1 to +1| Normalized torque demand |
| Motor thrust      | 0-1     | After mixing            |
| Motor PWM         | 1000-2000 | Microseconds           |

## Full State Conventions

| Data              | Access                    | Unit    |
|-------------------|---------------------------|---------|
| Roll angle        | `ahrs.roll`               | radians |
| Pitch angle       | `ahrs.pitch`              | radians |
| Yaw angle         | `ahrs.yaw`                | radians |
| Roll rate         | `ahrs.get_gyro().x`       | rad/s   |
| Pitch rate        | `ahrs.get_gyro().y`       | rad/s   |
| Yaw rate          | `ahrs.get_gyro().z`       | rad/s   |

- Angles are **ZYX Euler angles** (yaw → pitch → roll) extracted from the body-to-NED DCM.
- They describe **how the body is rotated relative to global NED frame**.
  - `ahrs.yaw = +0.5 rad` means nose is 0.5 rad CW from North (viewed from above).
  - `ahrs.roll = +0.3 rad` means right wing is 0.3 rad below horizontal.
  - `ahrs.pitch = +0.2 rad` means nose is 0.2 rad above horizontal.
- Angular rates (`get_gyro()`) are in **body frame**, not NED.

## ZYX Euler Rotation Convention

ZYX means rotations applied about **fixed global axes** in order: X (roll), Y (pitch), Z (yaw).

Matrix and quaternion form: `R = Rz * Ry * Rx`, `q = q_z * q_y * q_x`
— rightmost applies first to the vector.

This is **equivalent** to rotating in **body frame** in the order: yaw → pitch → roll
(each rotation about the current body axis). This is the intuitive version:

1. Yaw the body to a heading (rotate about body Z)
2. Pitch the nose up/down (rotate about new body Y)
3. Roll the wings (rotate about new body X)

**Intrinsic ZYX (body frame) = Extrinsic XYZ (fixed frame) = same rotation matrix and quaternion.**
