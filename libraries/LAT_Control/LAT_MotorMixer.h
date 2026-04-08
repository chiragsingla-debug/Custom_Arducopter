#pragma once
#include "LAT_Params.h"
#include <AP_Math/AP_Math.h>
#include <stdint.h>

#define LAT_NUM_MOTORS 4

class LAT_MotorMixer {
public:

    // Main update: torque commands + throttle → per-motor normalized thrust + limit flags
    void update(float throttle, float roll_torque, float pitch_torque, float yaw_torque,
                float battery_voltage, float dt);

    // Getters — per-motor normalized output (0 to 1)
    float get_motor_output(uint8_t i) const { return (i < LAT_NUM_MOTORS) ? _motor_out[i] : 0.0f; }

    // Getters — limit flags for rate controller anti-windup
    bool get_limit_roll() const { return _limit_roll; }
    bool get_limit_pitch() const { return _limit_pitch; }
    bool get_limit_yaw() const { return _limit_yaw; }
    bool get_limit_thrust() const { return _limit_thrust; }

    // Getter — rpy scale (for logging/debug)
    float get_rpy_scale() const { return _rpy_scale; }

private:

    // --- Internal functions ---
    void compensate_for_voltage(float battery_voltage);
    void calculate_throttle_thrust_for_max_rpy();
    void add_attitude_cmds();
    void add_throttle_cmd();
    void decompensate();

    // --- Input signals ---
    float _input_throttle = 0.0f;
    float _input_roll = 0.0f;
    float _input_pitch = 0.0f;
    float _input_yaw = 0.0f;

    // --- Compensation ---
    float _compensation_gain = 1.0f;
    float _voltage_filt = 1.0f;
    float _dt = 0.0025f;

    // --- Throttle management ---
    float _throttle_avg_max = 0.0f;            // Till how much value we agree to increase throttle input for attitude stabilization
    float _throttle_thrust_for_max_rpy = 0.0f; // Such signal that gives max attitude room (0.5 ideally) but we respect lower throttle inputs - do not want to increase there

    // --- Per-motor output (normalized 0 to 1) ---
    float _motor_out[LAT_NUM_MOTORS] = {0.0f, 0.0f, 0.0f, 0.0f};

    // --- RPY scale factor (applied when motors saturate) ---
    float _rpy_scale = 1.0f;

    // --- Limit flags ---
    bool _limit_roll = false;
    bool _limit_pitch = false;
    bool _limit_yaw = false;
    bool _limit_thrust = false;
};
