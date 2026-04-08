#pragma once
#include "LAT_Params.h"
#include <AP_Math/AP_Math.h>
#include <stdint.h>

#define LAT_NUM_MOTORS_PWM 4

class LAT_ThrustToPWM {
public:

    // Convert normalized motor thrust (0-1) to PWM
    void update(const float motor_thrust[LAT_NUM_MOTORS_PWM], float battery_voltage);

    // Getter — final PWM for each motor
    uint16_t get_pwm(uint8_t i) const { return (i < LAT_NUM_MOTORS_PWM) ? _pwm[i] : 0; }

private:

    // --- Internal functions ---

    // Inverse thrust curve: thrust (0-1) → uncompensated duty cycle (0-1) at V_max
    // Inverts the relationship: thrust = expo * duty^2 + (1-expo) * duty
    static float f_inv_thrust_to_duty_at_vmax(float thrust);

    // Get compensated duty cycle: account for battery voltage
    static float get_duty_cycle(float duty_uncompensated, float battery_voltage);

    // Get PWM from scaled duty cycle
    static uint16_t get_pwm_from_duty(float duty_scaled);

    // --- Per-motor pipeline ---

    // Raw motor thrust signals (0 to 1)
    float _raw_thrust[LAT_NUM_MOTORS_PWM] = {};

    // Uncompensated duty cycles (after inverse thrust curve at V_max)
    float _duty_uncompensated[LAT_NUM_MOTORS_PWM] = {};

    // Compensated duty cycles (after voltage compensation)
    float _duty_compensated[LAT_NUM_MOTORS_PWM] = {};

    // Scaled duty cycles (mapped to spin_min/spin_max range)
    float _duty_scaled[LAT_NUM_MOTORS_PWM] = {};

    // Final PWM output
    uint16_t _pwm[LAT_NUM_MOTORS_PWM] = {};
};
