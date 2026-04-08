#pragma once
#include "LAT_Params.h"
#include <AP_Math/AP_Math.h>
#include <stdint.h>

class LAT_RateControl {
public:

    // Main update: desired rates (rad/s) + gyro rates (rad/s) → normalized torque (-1 to +1)
    void update(float des_rate_roll, float des_rate_pitch, float des_rate_yaw,
                float gyro_roll, float gyro_pitch, float gyro_yaw,
                bool limit_roll, bool limit_pitch, bool limit_yaw,
                float dt);

    // Getters — normalized desired torque output for motor mixer
    float get_des_roll_torque() const { return _des_roll_torque; }
    float get_des_pitch_torque() const { return _des_pitch_torque; }
    float get_des_yaw_torque() const { return _des_yaw_torque; }

    // Reset integrators (call on mode switch / disarm)
    void reset();

private:

    // --- Per-axis control function ---
    float axis_control(float des_rate, float gyro_rate,
                       float &error, float &p_term, float &i_term, float &d_term,
                       float &p_ff_term, float &d_ff_term,
                       float &prev_des_rate_filt, float &prev_error_filt, float &prev_gyro_filt,
                       float &prev_pd,
                       float kp, float ki, float kd, float kp_ff, float kd_ff,
                       float i_max, bool limit, float dt);

    // --- Helper: first-order low pass filter ---
    static float low_pass_filter(float input, float prev_output, float cutoff_hz, float dt);

    // --- Roll axis ---
    float _roll_error = 0.0f;
    float _roll_p = 0.0f;
    float _roll_i = 0.0f;
    float _roll_d = 0.0f;
    float _roll_p_ff = 0.0f;
    float _roll_d_ff = 0.0f;
    float _roll_prev_des_rate_filt = 0.0f;
    float _roll_prev_error_filt = 0.0f;
    float _roll_prev_gyro_filt = 0.0f;
    float _roll_prev_pd = 0.0f;

    // --- Pitch axis ---
    float _pitch_error = 0.0f;
    float _pitch_p = 0.0f;
    float _pitch_i = 0.0f;
    float _pitch_d = 0.0f;
    float _pitch_p_ff = 0.0f;
    float _pitch_d_ff = 0.0f;
    float _pitch_prev_des_rate_filt = 0.0f;
    float _pitch_prev_error_filt = 0.0f;
    float _pitch_prev_gyro_filt = 0.0f;
    float _pitch_prev_pd = 0.0f;

    // --- Yaw axis ---
    float _yaw_error = 0.0f;
    float _yaw_p = 0.0f;
    float _yaw_i = 0.0f;
    float _yaw_d = 0.0f;
    float _yaw_p_ff = 0.0f;
    float _yaw_d_ff = 0.0f;
    float _yaw_prev_des_rate_filt = 0.0f;
    float _yaw_prev_error_filt = 0.0f;
    float _yaw_prev_gyro_filt = 0.0f;
    float _yaw_prev_pd = 0.0f;

    // --- Outputs: normalized desired torque (-1 to +1) ---
    float _des_roll_torque = 0.0f;
    float _des_pitch_torque = 0.0f;
    float _des_yaw_torque = 0.0f;
};
