#include "LAT_RateControl.h"


void LAT_RateControl::update(float des_rate_roll, float des_rate_pitch, float des_rate_yaw,
                              float gyro_roll, float gyro_pitch, float gyro_yaw,
                              bool limit_roll, bool limit_pitch, bool limit_yaw,
                              float dt)
{
    // Roll axis
    _des_roll_torque = axis_control(
        des_rate_roll, gyro_roll,
        _roll_error, _roll_p, _roll_i, _roll_d,
        _roll_p_ff, _roll_d_ff,
        _roll_prev_des_rate_filt, _roll_prev_error_filt, _roll_prev_gyro_filt,
        _roll_prev_pd,
        KP_RATE_TO_TORQUE_ROLL, KI_RATE_TO_TORQUE_ROLL, KD_RATE_TO_TORQUE_ROLL,
        KP_FF_RATE_TO_TORQUE_ROLL, KD_FF_RATE_TO_TORQUE_ROLL,
        IMAX_RATE_TO_TORQUE_ROLL, limit_roll, dt
    );

    // Pitch axis
    _des_pitch_torque = axis_control(
        des_rate_pitch, gyro_pitch,
        _pitch_error, _pitch_p, _pitch_i, _pitch_d,
        _pitch_p_ff, _pitch_d_ff,
        _pitch_prev_des_rate_filt, _pitch_prev_error_filt, _pitch_prev_gyro_filt,
        _pitch_prev_pd,
        KP_RATE_TO_TORQUE_PITCH, KI_RATE_TO_TORQUE_PITCH, KD_RATE_TO_TORQUE_PITCH,
        KP_FF_RATE_TO_TORQUE_PITCH, KD_FF_RATE_TO_TORQUE_PITCH,
        IMAX_RATE_TO_TORQUE_PITCH, limit_pitch, dt
    );

    // Yaw axis
    _des_yaw_torque = axis_control(
        des_rate_yaw, gyro_yaw,
        _yaw_error, _yaw_p, _yaw_i, _yaw_d,
        _yaw_p_ff, _yaw_d_ff,
        _yaw_prev_des_rate_filt, _yaw_prev_error_filt, _yaw_prev_gyro_filt,
        _yaw_prev_pd,
        KP_RATE_TO_TORQUE_YAW, KI_RATE_TO_TORQUE_YAW, KD_RATE_TO_TORQUE_YAW,
        KP_FF_RATE_TO_TORQUE_YAW, KD_FF_RATE_TO_TORQUE_YAW,
        IMAX_RATE_TO_TORQUE_YAW, limit_yaw, dt
    );

    // Clamp outputs to -1.0 to +1.0
    _des_roll_torque  = (_des_roll_torque  >  1.0f) ?  1.0f : (_des_roll_torque  < -1.0f) ? -1.0f : _des_roll_torque;
    _des_pitch_torque = (_des_pitch_torque >  1.0f) ?  1.0f : (_des_pitch_torque < -1.0f) ? -1.0f : _des_pitch_torque;
    _des_yaw_torque   = (_des_yaw_torque   >  1.0f) ?  1.0f : (_des_yaw_torque   < -1.0f) ? -1.0f : _des_yaw_torque;
}

float LAT_RateControl::axis_control(float des_rate, float gyro_rate,
                                     float &error, float &p_term, float &i_term, float &d_term,
                                     float &p_ff_term, float &d_ff_term,
                                     float &prev_des_rate_filt, float &prev_error_filt, float &prev_gyro_filt,
                                     float &prev_pd,
                                     float kp, float ki, float kd, float kp_ff, float kd_ff,
                                     float i_max, bool limit, float dt)
{
    // 1. LPF on desired rate
    float des_rate_filt = low_pass_filter(des_rate, prev_des_rate_filt, RATE_ERROR_LPF_CUTOFF_HZ, dt);

    // 2. Error = filtered desired - gyro
    error = des_rate_filt - gyro_rate;

    // 3. LPF on error → P term
    float error_filt = low_pass_filter(error, prev_error_filt, RATE_ERROR_LPF_CUTOFF_HZ, dt);
    prev_error_filt = error_filt;
    p_term = kp * error_filt;

    // 4. D term: LPF gyro, differentiate, multiply by -Kd
    //    Negative because D acts on measurement (opposing motion)
    float gyro_filt = low_pass_filter(gyro_rate, prev_gyro_filt, RATE_DTERM_LPF_CUTOFF_HZ, dt);
    d_term = (dt > 0.0f) ? kd * (prev_gyro_filt - gyro_filt) / dt : 0.0f;
    prev_gyro_filt = gyro_filt;

    // 5. PD term
    float pd_term = p_term + d_term;

    // PD scale boost if throttle slew rate > threshold
    // ************************ ToBeDone ************************//

    // 6. Slew rate limit on PD term
    float pd_delta = pd_term - prev_pd;
    float max_delta = MAX_PD_TERM_SLEW_RATE * dt;
    if (pd_delta > max_delta) {
        pd_term = prev_pd + max_delta;
    } else if (pd_delta < -max_delta) {
        pd_term = prev_pd - max_delta;
    }
    prev_pd = pd_term;

    // 7. Feedforward: uses filtered desired rate
    p_ff_term = kp_ff * des_rate_filt;
    d_ff_term = (dt > 0.0f) ? kd_ff * (des_rate_filt - prev_des_rate_filt) / dt : 0.0f;
    float ff_term = p_ff_term + d_ff_term;

    // Update prev desired rate filter (after D feedforward uses it)
    prev_des_rate_filt = des_rate_filt;

    // 8. I term: integrate only if not limited, or if error would reduce i_term
    if (!limit || (error * i_term <= 0.0f)) {
        i_term += ki * error * dt;
    }
    // Clamp I term
    i_term = (i_term > i_max) ? i_max : (i_term < -i_max) ? -i_max : i_term;

    // Actuator system id - added intentional injected constant value to study respone and draw out plant behavior
    // ************************ ToBeDone ************************//

    return (pd_term + ff_term + i_term);
}

float LAT_RateControl::low_pass_filter(float input, float prev_output, float cutoff_hz, float dt)
{
    if (cutoff_hz <= 0.0f || dt <= 0.0f) {
        return input;
    }
    float alpha = dt / (dt + 1.0f / (2.0f * M_PI * cutoff_hz));
    return alpha * input + (1.0f - alpha) * prev_output;
}

void LAT_RateControl::reset()
{
    _roll_i = 0.0f;  _pitch_i = 0.0f;  _yaw_i = 0.0f;
    _roll_prev_des_rate_filt = 0.0f;  _pitch_prev_des_rate_filt = 0.0f;  _yaw_prev_des_rate_filt = 0.0f;
    _roll_prev_error_filt = 0.0f;     _pitch_prev_error_filt = 0.0f;     _yaw_prev_error_filt = 0.0f;
    _roll_prev_gyro_filt = 0.0f;      _pitch_prev_gyro_filt = 0.0f;      _yaw_prev_gyro_filt = 0.0f;
    _roll_prev_pd = 0.0f;             _pitch_prev_pd = 0.0f;             _yaw_prev_pd = 0.0f;
    _des_roll_torque = 0.0f;          _des_pitch_torque = 0.0f;          _des_yaw_torque = 0.0f;
}
