#include "LAT_InputShaper.h"

// Input normalization, deadzone apply, cicular limiting
// Expo - soft curve on yaw rate. 

// Apply expo curve: soft center, full authority at extremes
static float apply_expo(float input, float expo)
{
    if (expo < 0.95f) {
        return (1.0f - expo) * input / (1.0f - expo * fabsf(input));
    }
    return input;
}

// Apply deadzone: zero out small inputs, rescale the rest to full range
static float apply_deadzone(float input, float dz)
{
    if (fabsf(input) < dz) {
        return 0.0f;
    }
    // Rescale so output goes from 0 at deadzone edge to ±1.0 at full stick
    float sign = (input > 0.0f) ? 1.0f : -1.0f;
    return sign * (fabsf(input) - dz) / (1.0f - dz);
}

void LAT_InputShaper::update(int16_t roll_in, int16_t pitch_in, int16_t yaw_in, int16_t throttle_in){

    // Map raw RC (1000-2000) to -1.0 to +1.0
    float roll_norm  = (roll_in - 1500) / 500.0f;
    float pitch_norm = (pitch_in - 1500) / 500.0f;
    float yaw_norm   = (yaw_in - 1500) / 500.0f;

    // Apply deadzone
    roll_norm  = apply_deadzone(roll_norm, LAT_STICK_DEADZONE);
    pitch_norm = apply_deadzone(pitch_norm, LAT_STICK_DEADZONE);
    yaw_norm   = apply_deadzone(yaw_norm, LAT_STICK_DEADZONE);

    // Circular limiting: constrain combined roll+pitch to unit circle
    // so diagonal stick doesn't exceed max angle
    Vector2f rp(roll_norm, pitch_norm);
    if (rp.length() > 1.0f) {
        rp.normalize();
        roll_norm  = rp.x;
        pitch_norm = rp.y;
    }

    // Scale to desired angles/rates
    _des_roll_rad      = roll_norm * _angle_max_rad;
    _des_pitch_rad     = pitch_norm * _angle_max_rad;
    _des_yaw_rate_rads = apply_expo(yaw_norm, LAT_YAW_EXPO) * _yaw_rate_max_rads;

    // Throttle: 1000-2000 → 0.0-1.0
    float thr = (throttle_in - 1000) / 1000.0f;
    _des_throttle = (thr < 0.0f) ? 0.0f : (thr > 1.0f) ? 1.0f : thr;

}