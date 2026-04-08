#pragma once
#include <stdint.h>
#include <AP_Math/AP_Math.h>
#include "LAT_Params.h"

class LAT_InputShaper {
public:
    // Process raw RC inputs into desired targets
    void update(int16_t roll_in, int16_t pitch_in, 
                int16_t yaw_in, int16_t throttle_in);

    // Getters
    float get_roll_rad() const { return _des_roll_rad; }
    float get_pitch_rad() const { return _des_pitch_rad; }
    float get_yaw_rate_rads() const { return _des_yaw_rate_rads; }
    float get_throttle() const { return _des_throttle; }

    // Config setters (or make public, or use AP_Param later)
    void set_angle_max_rad(float max) { _angle_max_rad = max; }
    void set_yaw_rate_max_rads(float max) { _yaw_rate_max_rads = max; }

private:
    // Outputs
    float _des_roll_rad;
    float _des_pitch_rad;
    float _des_yaw_rate_rads;
    float _des_throttle;

    // Config
    float _angle_max_rad = MAX_ANGLE_INPUT_RADS;
    float _yaw_rate_max_rads = MAX_YAW_RATE_INPUT_RADS;
};

