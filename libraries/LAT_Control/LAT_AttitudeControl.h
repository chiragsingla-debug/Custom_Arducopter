#pragma once
#include "LAT_Params.h"
#include <AP_Math/AP_Math.h>
#include <stdint.h>

class LAT_AttitudeControl {
public:

    // Initialize targets to current attitude — call on mode entry
    void reset(const Quaternion &body_quat);

    // Main control function — call this each loop
    // Takes desired roll/pitch (rad), yaw_rate (rad/s) from input shaper
    // and current state from AHRS
    void update(float des_roll_rad, float des_pitch_rad, float des_yaw_rate_rads,
                const Quaternion &body_quat,
                float gyro_x, float gyro_y, float gyro_z,
                float dt);

    // Getters — output desired body-frame rates for motor mixer
    float get_des_rate_roll() const { return _des_rate_roll; }
    float get_des_rate_pitch() const { return _des_rate_pitch; }
    float get_des_rate_yaw() const { return _des_rate_yaw; }

    // Getters — for logging/debugging
    float get_angle_error_roll() const { return _angle_error_roll; }
    float get_angle_error_pitch() const { return _angle_error_pitch; }
    float get_angle_error_yaw() const { return _angle_error_yaw; }
    float get_target_roll() const { return _target_roll; }
    float get_target_pitch() const { return _target_pitch; }
    float get_target_yaw() const { return _target_yaw; }
    float get_target_rate_roll_bf() const { return _target_rate_roll_bf; }
    float get_target_rate_pitch_bf() const { return _target_rate_pitch_bf; }
    float get_target_rate_yaw_bf() const { return _target_rate_yaw_bf; }
    const Quaternion& get_target_quat() const { return _target_quat; }
    const Quaternion& get_body_quat() const { return _body_quat; }
    float get_rate_pitch_sqrt() const { return _rate_pitch_sqrt; }
    float get_last_des_pitch() const { return _last_des_pitch; }

private:

    // --- Internal functions ---

    // Update target quaternion from desired roll, pitch, yaw
    void track_targets(float des_roll_rad, float des_pitch_rad, float des_yaw_rate_rads, float dt);

    // Decompose target quaternion into thrust vector and heading components
    void decompose_thrust_vec_and_heading();

    // Compute desired angular rates in body frame from attitude error
    void get_desired_angular_rates_body_frame();

    // Reduce yaw authority when roll/pitch error is large
    void yaw_deprioritization();

    // --- Helper functions ---

    // Quaternion multiplication: q_result = q1 * q2
    static Quaternion quat_multiply(const Quaternion &q1, const Quaternion &q2);

    // Quaternion inverse (conjugate for unit quaternions): negates vector part
    static Quaternion quat_inverse(const Quaternion &q);

    // Rotate a 3D vector by quaternion: result = q * v * q⁻¹
    static Vector3f quat_rotate_vec(const Quaternion &q, const Vector3f &v);

    // Euler ZYX to quaternion
    static Quaternion euler_zyx_to_quat(float roll, float pitch, float yaw);

    // Quaternion to Euler ZYX
    static void quat_to_euler_zyx(const Quaternion &q, float &roll, float &pitch, float &yaw);

    // Sqrt controller: P controller with sqrt near zero for smooth response
    static float sqrt_controller(float error, float kP, float accel_max, float dt);

    // Inverse of sqrt controller
    static float inv_sqrt_controller(float rate, float p, float second_ord_lim);

    // --- State variables ---

    // Target attitude (Used for internal tracking - smoothed desired angle values)
    float _target_roll = 0.0f;
    float _target_pitch = 0.0f;
    float _target_yaw = 0.0f;
    Quaternion _target_quat{1.0f, 0.0f, 0.0f, 0.0f};

    // Target rates in global/NED frame (From sqrt control on target vs desired)
    float _target_rate_roll = 0.0f;
    float _target_rate_pitch = 0.0f;
    float _target_rate_yaw = 0.0f;

    // Target rates in body frame (rotated via target quat)
    float _target_rate_roll_bf = 0.0f;
    float _target_rate_pitch_bf = 0.0f;
    float _target_rate_yaw_bf = 0.0f;

    // Body quaternion and thrust vector quaternion
    Quaternion _body_quat{1.0f, 0.0f, 0.0f, 0.0f};
    Quaternion _thrust_vec_quat{1.0f, 0.0f, 0.0f, 0.0f};

    // Angle errors (Error between target and actual angles - decomposed into thrust-vec & heading)
    float _angle_error_roll = 0.0f;
    float _angle_error_pitch = 0.0f;
    float _angle_error_yaw = 0.0f;

    // Desired body-frame rates (output)
    float _des_rate_roll = 0.0f;
    float _des_rate_pitch = 0.0f;
    float _des_rate_yaw = 0.0f;

    // Debug: rate from sqrt controller (before feedforward added)
    float _rate_pitch_sqrt = 0.0f;

    // Debug: last desired pitch input (for logging)
    float _last_des_pitch = 0.0f;

    // Timestep
    float _dt = 0.0025f;

    // Gyro (body frame, stored for yaw deprioritization)
    float _gyro_z = 0.0f;

    // Yaw deprioritization
    float _yaw_depriority_factor = 1.0f;
};
