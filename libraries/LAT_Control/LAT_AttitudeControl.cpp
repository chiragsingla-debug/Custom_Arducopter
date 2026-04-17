#include "LAT_AttitudeControl.h"


// ============================================================
// Reset — initialize targets to current attitude on mode entry
// ============================================================

void LAT_AttitudeControl::reset(const Quaternion &body_quat)
{
    _body_quat = body_quat;
    _target_quat = body_quat;

    // Extract Euler angles from current attitude
    float roll, pitch, yaw;
    body_quat.to_euler(roll, pitch, yaw);
    _target_roll = roll;
    _target_pitch = pitch;
    _target_yaw = yaw;

    // Zero all rates and errors
    _target_rate_roll = 0.0f;
    _target_rate_pitch = 0.0f;
    _target_rate_yaw = 0.0f;
    _target_rate_roll_bf = 0.0f;
    _target_rate_pitch_bf = 0.0f;
    _target_rate_yaw_bf = 0.0f;
    _angle_error_roll = 0.0f;
    _angle_error_pitch = 0.0f;
    _angle_error_yaw = 0.0f;
    _des_rate_roll = 0.0f;
    _des_rate_pitch = 0.0f;
    _des_rate_yaw = 0.0f;
    _yaw_depriority_factor = 1.0f;
}

// ============================================================
// Main control function
// ============================================================

void LAT_AttitudeControl::update(float des_roll_rad, float des_pitch_rad, float des_yaw_rate_rads,
                                  const Quaternion &body_quat,
                                  float gyro_x, float gyro_y, float gyro_z,
                                  float dt)
{
    _dt = dt;
    _body_quat = body_quat;
    _gyro_z = gyro_z;
    _last_des_pitch = des_pitch_rad;
    track_targets(des_roll_rad, des_pitch_rad, des_yaw_rate_rads, dt);
    decompose_thrust_vec_and_heading();
    get_desired_angular_rates_body_frame();
    yaw_deprioritization();
}


// ============================================================
// Internal control pipeline
// ============================================================

void LAT_AttitudeControl::track_targets(float des_roll_rad, float des_pitch_rad, float des_yaw_rate_rads, float dt)
{
    float error_target_vs_desired_roll = des_roll_rad - _target_roll;
    float error_target_vs_desired_pitch = des_pitch_rad - _target_pitch;
    
    _target_rate_roll += constrain_float(sqrt_controller(error_target_vs_desired_roll, KP_ANGLE_TO_RATE_ROLL_CONTROL, ANGULAR_ACCN_MAX_ROLL, dt) - _target_rate_roll, -ANGULAR_ACCN_MAX_ROLL*dt, ANGULAR_ACCN_MAX_ROLL*dt);
    _target_rate_pitch += constrain_float(sqrt_controller(error_target_vs_desired_pitch, KP_ANGLE_TO_RATE_PITCH_CONTROL, ANGULAR_ACCN_MAX_PITCH, dt) - _target_rate_pitch, -ANGULAR_ACCN_MAX_PITCH*dt, ANGULAR_ACCN_MAX_PITCH*dt);
    _target_rate_yaw = des_yaw_rate_rads;

    _target_roll += _target_rate_roll*dt;
    _target_pitch += _target_rate_pitch*dt;
    _target_yaw += _target_rate_yaw*dt;

    _target_quat = euler_zyx_to_quat(_target_roll, _target_pitch, _target_yaw);

    // Convert Euler rates to body-frame angular velocities
    // Using ZYX (321) kinematic relationship
    const float sin_r = sinf(_target_roll);
    const float cos_r = cosf(_target_roll);
    const float sin_p = sinf(_target_pitch);
    const float cos_p = cosf(_target_pitch);

    _target_rate_roll_bf  = _target_rate_roll - sin_p * _target_rate_yaw;
    _target_rate_pitch_bf = cos_r * _target_rate_pitch + sin_r * cos_p * _target_rate_yaw;
    _target_rate_yaw_bf   = -sin_r * _target_rate_pitch + cos_r * cos_p * _target_rate_yaw;
}

void LAT_AttitudeControl::decompose_thrust_vec_and_heading()
{
    // Thrust direction in any body frame is [0, 0, -1] (props point up)
    const Vector3f thrust_vec_up(0.0f, 0.0f, -1.0f);

    // Step 1: Get thrust vectors in NED frame
    Vector3f target_thrust_ned = quat_rotate_vec(_target_quat, thrust_vec_up);
    Vector3f body_thrust_ned = quat_rotate_vec(_body_quat, thrust_vec_up);

    // Step 2: Find rotation from body thrust to target thrust
    // Axis = cross product (perpendicular to both), angle = acos(dot product)
    Vector3f thrust_cross = body_thrust_ned % target_thrust_ned;
    float dot = body_thrust_ned * target_thrust_ned;
    dot = (dot < -1.0f) ? -1.0f : (dot > 1.0f) ? 1.0f : dot;
    float thrust_error_angle = acosf(dot);

    // Normalize the rotation axis
    float cross_len = thrust_cross.length();
    if (cross_len > 0.0f && thrust_error_angle > 0.0f) {
        thrust_cross /= cross_len;
    } else {
        thrust_cross = thrust_vec_up;
        thrust_error_angle = 0.0f;
    }

    // Step 3: Rotate axis from NED to body frame
    Vector3f thrust_cross_body = quat_rotate_vec(quat_inverse(_body_quat), thrust_cross);

    // Build thrust vector correction quaternion (in body frame)
    // q = [cos(angle/2), sin(angle/2) * axis]
    float half_angle = thrust_error_angle * 0.5f;
    _thrust_vec_quat = Quaternion(
        cosf(half_angle),
        sinf(half_angle) * thrust_cross_body.x,
        sinf(half_angle) * thrust_cross_body.y,
        sinf(half_angle) * thrust_cross_body.z
    );

    // Roll/pitch error = x,y components of thrust correction axis-angle
    _angle_error_roll = thrust_cross_body.x * thrust_error_angle;
    _angle_error_pitch = thrust_cross_body.y * thrust_error_angle;

    // Step 4: Heading correction = what's left after thrust correction
    // q_heading = q_thrust⁻¹ * q_body⁻¹ * q_target
    Quaternion heading_correction = quat_multiply(
        quat_multiply(quat_inverse(_thrust_vec_quat), quat_inverse(_body_quat)),
        _target_quat
    );

    // Yaw error = z component of heading correction axis-angle
    // Extract axis-angle from heading quaternion
    float heading_angle = 2.0f * acosf((heading_correction.q1 < -1.0f) ? -1.0f :
                                        (heading_correction.q1 > 1.0f) ? 1.0f :
                                         heading_correction.q1);
    if (heading_angle > M_PI) {
        heading_angle -= 2.0f * M_PI;
    }
    // For small angles, q4 (z component) ≈ sin(angle/2) * z_axis ≈ angle/2
    // heading_correction should be nearly pure Z rotation, so z component dominates
    float sin_half = sinf(heading_angle * 0.5f);
    if (fabsf(sin_half) > 0.0f) {
        _angle_error_yaw = heading_correction.q4 / sin_half * heading_angle;
    } else {
        _angle_error_yaw = 0.0f;
    }

    // Here Ardupilot limits _angle_error_yaw by calculating feasible max via Inv sqrt control
    // And uses that to de-accumulate target_quat and target angles
    // ************************ ToBeDone ************************//
}

void LAT_AttitudeControl::get_desired_angular_rates_body_frame()
{
    // Sqrt controller on angle errors → desired angular rates (body frame)
    // Uses accel_max / 2 to leave headroom for feedforward (same as ArduPilot)
    float rate_roll = sqrt_controller(_angle_error_roll,
                                       KP_ANGLE_TO_RATE_ROLL_CONTROL,
                                       ANGULAR_ACCN_MAX_ROLL * 0.5f, _dt);

    float rate_pitch = sqrt_controller(_angle_error_pitch,
                                        KP_ANGLE_TO_RATE_PITCH_CONTROL,
                                        ANGULAR_ACCN_MAX_PITCH * 0.5f, _dt);

    float rate_yaw = sqrt_controller(_angle_error_yaw,
                                      KP_ANGLE_TO_RATE_YAW_CONTROL,
                                      ANGULAR_ACCN_MAX_YAW * 0.5f, _dt);
                                      
    // Angle p boost if throttle slew rate > threshold
    // ************************ ToBeDone ************************//

    // Clamp to max angular rates (0 = unlimited)
    if (ANGULAR_RATE_MAX_ROLL > 0) {
        rate_roll  = constrain_float(rate_roll, -ANGULAR_RATE_MAX_ROLL, ANGULAR_RATE_MAX_ROLL);
    }
    if (ANGULAR_RATE_MAX_PITCH > 0) {
        rate_pitch = constrain_float(rate_pitch, -ANGULAR_RATE_MAX_PITCH, ANGULAR_RATE_MAX_PITCH);
    }
    if (ANGULAR_RATE_MAX_YAW > 0) {
        rate_yaw   = constrain_float(rate_yaw, -ANGULAR_RATE_MAX_YAW, ANGULAR_RATE_MAX_YAW);
    }

    // Save for logging
    _rate_pitch_sqrt = rate_pitch;

    // Add feedforward from target rates (already in body frame)
    _des_rate_roll  = rate_roll  + _target_rate_roll_bf;
    _des_rate_pitch = rate_pitch + _target_rate_pitch_bf;
    _des_rate_yaw   = rate_yaw   + _target_rate_yaw_bf;
}

void LAT_AttitudeControl::yaw_deprioritization()
{
    // Calculate overall thrust vector error angle from roll/pitch errors
    float thrust_error_angle = sqrtf(_angle_error_roll * _angle_error_roll +
                                      _angle_error_pitch * _angle_error_pitch);

    const float thresh = THRUST_VEC_ERROR_ANGLE_THRESHOLD;

    if (thrust_error_angle > 2.0f * thresh) {
        // Thrust vector way off — abandon yaw control, just track current yaw rate
        _des_rate_yaw = _gyro_z;
    } else if (thrust_error_angle > thresh) {
        // Blend between yaw control and current yaw rate
        _yaw_depriority_factor = 1.0f - (thrust_error_angle - thresh) / thresh;
        _des_rate_yaw = (1.0f - _yaw_depriority_factor) * _gyro_z +
                         _yaw_depriority_factor * _des_rate_yaw;
    }
    // else: thrust error small, keep _des_rate_yaw unchanged
}


// ============================================================
// Helper functions
// ============================================================

Quaternion LAT_AttitudeControl::quat_multiply(const Quaternion &q1, const Quaternion &q2)
{
    return Quaternion(
        q1.q1*q2.q1 - q1.q2*q2.q2 - q1.q3*q2.q3 - q1.q4*q2.q4,   // w
        q1.q1*q2.q2 + q1.q2*q2.q1 + q1.q3*q2.q4 - q1.q4*q2.q3,   // x
        q1.q1*q2.q3 - q1.q2*q2.q4 + q1.q3*q2.q1 + q1.q4*q2.q2,   // y
        q1.q1*q2.q4 + q1.q2*q2.q3 - q1.q3*q2.q2 + q1.q4*q2.q1    // z
    );
}

Quaternion LAT_AttitudeControl::quat_inverse(const Quaternion &q)
{
    // For unit quaternions, inverse = conjugate (negate vector part)
    return Quaternion(q.q1, -q.q2, -q.q3, -q.q4);
}

Vector3f LAT_AttitudeControl::quat_rotate_vec(const Quaternion &q, const Vector3f &v)
{
    // result = q * [0,v] * q⁻¹
    Quaternion v_quat(0.0f, v.x, v.y, v.z);
    Quaternion q_inv = quat_inverse(q);
    Quaternion result = quat_multiply(quat_multiply(q, v_quat), q_inv);
    return Vector3f(result.q2, result.q3, result.q4);
}

Quaternion LAT_AttitudeControl::euler_zyx_to_quat(float roll, float pitch, float yaw)
{
    const float cr = cosf(roll * 0.5f);
    const float sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f);
    const float sp = sinf(pitch * 0.5f);
    const float cy = cosf(yaw * 0.5f);
    const float sy = sinf(yaw * 0.5f);

    // q = q_yaw * q_pitch * q_roll (ZYX order)
    return Quaternion(
        cr*cp*cy + sr*sp*sy,   // w
        sr*cp*cy - cr*sp*sy,   // x
        cr*sp*cy + sr*cp*sy,   // y
        cr*cp*sy - sr*sp*cy    // z
    );
}

void LAT_AttitudeControl::quat_to_euler_zyx(const Quaternion &q, float &roll, float &pitch, float &yaw)
{
}

float LAT_AttitudeControl::sqrt_controller(float error, float kP, float accel_max, float dt)
{
    float correction_rate;

    if (accel_max <= 0.0f || kP <= 0.0f) {
        // no acceleration limit — plain P controller
        correction_rate = error * kP;
    } else {
        // breakpoint: the error at which we switch from linear to sqrt
        float linear_dist = accel_max / sq(kP);

        if (fabsf(error) < linear_dist) {
            // small error: plain P, slope = kP
            correction_rate = error * kP;
        } else {
            // large error: sqrt profile
            correction_rate = safe_sqrt(2.0f * accel_max * (fabsf(error) - linear_dist * 0.5f))
                              * ((error > 0.0f) ? 1.0f : -1.0f);
        }
    }

    // if dt > 0, clamp so correction doesn't overshoot in one step
    if (!is_zero(dt)) {
        float max_rate = fabsf(error) / dt;
        correction_rate = constrain_float(correction_rate, -max_rate, max_rate);
    }
    return correction_rate;
}

float LAT_AttitudeControl::inv_sqrt_controller(float rate, float p, float second_ord_lim)
{
    return 0.0f;
}
