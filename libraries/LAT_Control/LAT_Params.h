#pragma once

#include <AP_Math/AP_Math.h>

// V0.2 — validated on hardware (CubeOrangePlus), stable flight in LAT_CUSTOM mode

// Input shaper
#define MAX_ANGLE_INPUT_RADS                (DEG_TO_RAD*35)
#define MAX_YAW_RATE_INPUT_RADS             (DEG_TO_RAD*100)
#define MAX_THROTTLE_INPUT                  10
#define LAT_STICK_DEADZONE                  0.05f   // 5% deadzone around center
#define LAT_YAW_EXPO                        0.5f    // yaw expo: 0=linear, 0.9=very soft center


// Attitude Control
#define KP_ANGLE_TO_RATE_ROLL_CONTROL       3.0f
#define KP_ANGLE_TO_RATE_PITCH_CONTROL      3.0f
#define KP_ANGLE_TO_RATE_YAW_CONTROL        2.0f
#define ANGULAR_ACCN_MAX_ROLL               15.2f    // 1100 deg/s²
#define ANGULAR_ACCN_MAX_PITCH              15.2f    // 1100 deg/s²
#define ANGULAR_ACCN_MAX_YAW                4.7f     // 270 deg/s²
#define ANGULAR_RATE_MAX_ROLL               0        // 0 = unlimited
#define ANGULAR_RATE_MAX_PITCH              0        // 0 = unlimited
#define ANGULAR_RATE_MAX_YAW                0        // 0 = unlimited

#define THRUST_VEC_ERROR_ANGLE_THRESHOLD    (DEG_TO_RAD*30)   // yaw deprioritization threshold


// Rate Control — Roll
#define KP_RATE_TO_TORQUE_ROLL              0.1f
#define KI_RATE_TO_TORQUE_ROLL              0.01f
#define KD_RATE_TO_TORQUE_ROLL              0.001f
#define KP_FF_RATE_TO_TORQUE_ROLL           0.0f
#define KD_FF_RATE_TO_TORQUE_ROLL           0.0f
#define IMAX_RATE_TO_TORQUE_ROLL            0.5f

// Rate Control — Pitch
#define KP_RATE_TO_TORQUE_PITCH             0.1f
#define KI_RATE_TO_TORQUE_PITCH             0.01f
#define KD_RATE_TO_TORQUE_PITCH             0.001f
#define KP_FF_RATE_TO_TORQUE_PITCH          0.0f
#define KD_FF_RATE_TO_TORQUE_PITCH          0.0f
#define IMAX_RATE_TO_TORQUE_PITCH           0.5f

// Rate Control — Yaw
#define KP_RATE_TO_TORQUE_YAW               0.18f
#define KI_RATE_TO_TORQUE_YAW               0.018f
#define KD_RATE_TO_TORQUE_YAW               0.0f
#define KP_FF_RATE_TO_TORQUE_YAW            0.0f
#define KD_FF_RATE_TO_TORQUE_YAW            0.0f
#define IMAX_RATE_TO_TORQUE_YAW             0.5f

// Rate Control — Filter
#define RATE_ERROR_LPF_CUTOFF_HZ            20.0f
#define RATE_DTERM_LPF_CUTOFF_HZ            20.0f    // yaw should be 2.5 Hz ideally
#define MAX_PD_TERM_SLEW_RATE               20.0f    // max change in PD output per second (normalized units/s)


// Motor Mixer — Quad X frame geometry (from CONVENTIONS.md)
// Motor 0: Front-Right CCW (+45°)
// Motor 1: Rear-Left   CCW (-135°)
// Motor 2: Front-Left  CW  (-45°)
// Motor 3: Rear-Right  CW  (+135°)
constexpr float LAT_ROLL_FACTOR[4]    = {-1.0f,  1.0f,  1.0f, -1.0f};
constexpr float LAT_PITCH_FACTOR[4]   = { 1.0f, -1.0f,  1.0f, -1.0f};
constexpr float LAT_YAW_FACTOR[4]     = { 1.0f,  1.0f, -1.0f, -1.0f};
constexpr float LAT_THRUST_FACTOR[4]  = { 1.0f,  1.0f,  1.0f,  1.0f};

// throttle_rpy_mix in ardupilot (0 -> same throttle as input, 1 -> respect attitude allotment more)
// Basically -> How much we respect attitude stabilization wrt throttle input
#define THRUST_VS_ATTITUDE_ROOM_FACTOR  0.5f
#define LAT_THROTTLE_HOVER              0.5f     // estimated hover throttle (0 to 1)
#define MIN_YAW_ROOM_RESERVED_IF_REQD   0.2f     // minimum yaw authority preserved

// Thrust-PWM curve linearity exponent (0 = linear, 0.65 = typical)
#define LAT_THRUST_CURVE_EXPO           0.65f

// Battery voltage compensation
#define LAT_BATTERY_VOLTAGE_MAX         16.2f    // fully charged voltage
#define LAT_BATTERY_VOLTAGE_MIN         14.0f    // minimum safe voltage
#define LAT_VOLTAGE_FILTER_CUTOFF_HZ    0.5f     // slow filter on voltage

// Throttle idle threshold — below this throttle input (0-1), motors spin at idle
#define LAT_THROTTLE_IDLE_THRESHOLD     0.1f

// Thrust to PWM mapping
#define LAT_MIN_MOTOR_DUTY_CYCLE        0.15f    // minimum duty cycle (spin_min)
#define LAT_MAX_MOTOR_DUTY_CYCLE        0.95f    // maximum duty cycle (spin_max)
#define LAT_ZERO_PWM_SIGNAL             1000     // PWM at 0% duty
#define LAT_FULL_PWM_SIGNAL             2000     // PWM at 100% duty
