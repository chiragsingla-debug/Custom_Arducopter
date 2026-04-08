#include "LAT_MotorMixer.h"


void LAT_MotorMixer::update(float throttle, float roll_torque, float pitch_torque, float yaw_torque,
                             float battery_voltage, float dt)
{
    // Store dt for internal use
    _dt = dt;

    // Store raw inputs
    _input_throttle = throttle;
    _input_roll = roll_torque;
    _input_pitch = pitch_torque;
    _input_yaw = yaw_torque;

    // 1. Scale inputs up to compensate for battery voltage sag
    compensate_for_voltage(battery_voltage);

    // 2. Calculate throttle level that maximizes attitude authority
    calculate_throttle_thrust_for_max_rpy();

    // 3. Mix roll, pitch, yaw into per-motor signals, set limit flags
    add_attitude_cmds();

    // 4. Add throttle, scale rpy if needed, clamp, set limit flags
    add_throttle_cmd();

    // 5. Undo voltage compensation so output is true normalized thrust
    decompensate();

    // 6. Final clamp motor outputs to [0, 1]
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        _motor_out[i] = (_motor_out[i] < 0.0f) ? 0.0f : (_motor_out[i] > 1.0f) ? 1.0f : _motor_out[i];
    }
}

void LAT_MotorMixer::compensate_for_voltage(float battery_voltage)
{
    // Normalize: V_rest / V_max
    float v_norm = battery_voltage / LAT_BATTERY_VOLTAGE_MAX;

    // Clamp to [V_min/V_max, 1.0]
    float v_min_norm = LAT_BATTERY_VOLTAGE_MIN / LAT_BATTERY_VOLTAGE_MAX;
    v_norm = (v_norm < v_min_norm) ? v_min_norm : (v_norm > 1.0f) ? 1.0f : v_norm;

    // LPF on normalized voltage
    float alpha = _dt / (_dt + 1.0f / (2.0f * M_PI * LAT_VOLTAGE_FILTER_CUTOFF_HZ));
    _voltage_filt = alpha * v_norm + (1.0f - alpha) * _voltage_filt;

    // Compensation gain: 1 / (expo * vf^2 + (1-expo) * vf)
    float e = LAT_THRUST_CURVE_EXPO;
    float vf = _voltage_filt;
    _compensation_gain = 1.0f / (e * vf * vf + (1.0f - e) * vf);

    // Ardupilot also includes air density compensation - rpm vs thrust relation changes as density = f(alt) changes
    // ************************ ToBeDone ************************//

    // Apply to all inputs
    _input_throttle *= _compensation_gain;
    _input_roll     *= _compensation_gain;
    _input_pitch    *= _compensation_gain;
    _input_yaw      *= _compensation_gain;
}

void LAT_MotorMixer::calculate_throttle_thrust_for_max_rpy()
{
    // In ardupilot: THRUST_VS_ATTITUDE_ROOM_FACTOR also changes dnamically based on control mode
    // It increases faster but decreases slowly based on slew limits
    // ************************ ToBeDone ************************//

    // Blend between pilot throttle and hover throttle based on attitude room factor
    float factor = THRUST_VS_ATTITUDE_ROOM_FACTOR;
    float blended = _input_throttle * (1.0f - factor) + LAT_THROTTLE_HOVER * factor;
    _throttle_avg_max = (_input_throttle > blended) ? _input_throttle : blended;

    // Throttle level that gives maximum room for attitude corrections (0.5 = center)
    _throttle_thrust_for_max_rpy = (_throttle_avg_max < 0.5f) ? _throttle_avg_max : 0.5f;

    // It clamps value of this var based on battery current limit if current consumption increases
    // Disabled by default
    // ************************ ToBeDone ************************//
}

void LAT_MotorMixer::add_attitude_cmds()
{
    // 1. Add roll and pitch torque to each motor output
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        _motor_out[i] = _input_roll * LAT_ROLL_FACTOR[i] + _input_pitch * LAT_PITCH_FACTOR[i];
    }

    // 2. Calculate yaw headroom per motor
    float yaw_allowed = 1.0f;  // start with maximum
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        if (fabsf(LAT_YAW_FACTOR[i]) < 0.01f) {
            continue;  // skip motors with no yaw authority
        }

        // Best throttle signal for this motor (roll+pitch offset + throttle for max rpy)
        float motor_best_thr = _throttle_thrust_for_max_rpy + _motor_out[i];

        // Calculate room for yaw on this motor
        float motor_room;
        if ((_input_yaw * LAT_YAW_FACTOR[i]) > 0.0f) {
            // Yaw wants to increase this motor — room to upper limit
            motor_room = 1.0f - motor_best_thr;
        } else {
            // Yaw wants to decrease this motor — room to lower limit
            motor_room = motor_best_thr;
        }
        motor_room = (motor_room > 0.0f) ? motor_room : 0.0f;

        // Yaw allowed = min room across all motors, divided by yaw factor magnitude
        float this_yaw_allowed = motor_room / fabsf(LAT_YAW_FACTOR[i]);
        if (this_yaw_allowed < yaw_allowed) {
            yaw_allowed = this_yaw_allowed;
        }
    }

    // 3. Ensure minimum yaw authority
    yaw_allowed = (yaw_allowed > MIN_YAW_ROOM_RESERVED_IF_REQD) ? yaw_allowed : MIN_YAW_ROOM_RESERVED_IF_REQD;

    // 4. Clamp yaw torque input
    float yaw_clamped = _input_yaw;
    if (yaw_clamped > yaw_allowed) {
        yaw_clamped = yaw_allowed;
        _limit_yaw = true;
    } else if (yaw_clamped < -yaw_allowed) {
        yaw_clamped = -yaw_allowed;
        _limit_yaw = true;
    } else {
        _limit_yaw = false;
    }

    // 5. Add yaw to each motor output
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        _motor_out[i] += yaw_clamped * LAT_YAW_FACTOR[i];
    }
}

void LAT_MotorMixer::add_throttle_cmd()
{
    // Reset limit flags
    _limit_roll = false;
    _limit_pitch = false;
    _limit_thrust = false;

    // 1. Find min/max attitude signal across all motors
    float att_min = _motor_out[0];
    float att_max = _motor_out[0];
    for (uint8_t i = 1; i < LAT_NUM_MOTORS; i++) {
        if (_motor_out[i] < att_min) att_min = _motor_out[i];
        if (_motor_out[i] > att_max) att_max = _motor_out[i];
    }

    // 2. Calculate rpy_scale
    _rpy_scale = 1.0f;
    if ((att_max - att_min) > 1.0f) {
        _rpy_scale = 1.0f / (att_max - att_min);
        _limit_roll = true;
        _limit_pitch = true;
    }
    if ((_throttle_avg_max + att_min) < 0.0f) {
        float scale_low = -_throttle_avg_max / att_min;
        if (scale_low < _rpy_scale) {
            _rpy_scale = scale_low;
            _limit_roll = true;
            _limit_pitch = true;
        }
    }

    // 3. Apply rpy_scale to min/max
    att_min *= _rpy_scale;
    att_max *= _rpy_scale;

    // 4. Minimum throttle to keep all motors above zero
    float min_throttle = -att_min;

    // 5. Throttle adjustment
    float thr_adj = _input_throttle - min_throttle;

    // 6. Improve throttle adjustment
    if (_rpy_scale < 1.0f) {
        // Attitude is being scaled down — don't add extra throttle
        thr_adj = 0.0f;
        _limit_roll = true;
        _limit_pitch = true;
        _limit_yaw = true;
    } else if (thr_adj < 0.0f) {
        // Throttle input below minimum needed — clamp
        thr_adj = 0.0f;
    } else if (thr_adj > (1.0f - (att_max + min_throttle))) {
        // Throttle would push motors above 1.0 — clamp
        thr_adj = 1.0f - (att_max + min_throttle);
        _limit_thrust = true;
    }

    // 7. Final throttle signal
    float final_throttle = min_throttle + thr_adj;

    // 8. Compute final motor outputs
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        _motor_out[i] = final_throttle * LAT_THRUST_FACTOR[i] + _rpy_scale * _motor_out[i];
    }
}

void LAT_MotorMixer::decompensate()
{
    for (uint8_t i = 0; i < LAT_NUM_MOTORS; i++) {
        _motor_out[i] /= _compensation_gain;
    }
}
