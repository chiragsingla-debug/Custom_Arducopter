#include "LAT_ThrustToPWM.h"


void LAT_ThrustToPWM::update(const float motor_thrust[LAT_NUM_MOTORS_PWM], float battery_voltage)
{
    for (uint8_t i = 0; i < LAT_NUM_MOTORS_PWM; i++) {
        // Store raw thrust (clamped 0-1)
        _raw_thrust[i] = (motor_thrust[i] < 0.0f) ? 0.0f : (motor_thrust[i] > 1.0f) ? 1.0f : motor_thrust[i];

        // Inverse thrust curve → uncompensated duty at V_max
        _duty_uncompensated[i] = f_inv_thrust_to_duty_at_vmax(_raw_thrust[i]);

        // Compensate for current battery voltage
        _duty_compensated[i] = get_duty_cycle(_duty_uncompensated[i], battery_voltage);

        // Scale to [spin_min, spin_max] range
        // duty_scaled = spin_min + duty_compensated * (spin_max - spin_min)
        _duty_scaled[i] = LAT_MIN_MOTOR_DUTY_CYCLE + _duty_compensated[i] * (LAT_MAX_MOTOR_DUTY_CYCLE - LAT_MIN_MOTOR_DUTY_CYCLE);

        // Convert to PWM
        _pwm[i] = get_pwm_from_duty(_duty_scaled[i]);
    }
}

float LAT_ThrustToPWM::f_inv_thrust_to_duty_at_vmax(float thrust)
{
    // Inverts: thrust = expo * d^2 + (1-expo) * d
    // Quadratic: expo*d^2 + (1-expo)*d - thrust = 0
    // d = (-(1-e) + sqrt((1-e)^2 + 4*e*thrust)) / (2*e)

    float e = LAT_THRUST_CURVE_EXPO;

    if (thrust <= 0.0f) {
        return 0.0f;
    }
    if (thrust >= 1.0f) {
        return 1.0f;
    }

    if (e < 0.01f) {
        // Linear: thrust = duty
        return thrust;
    }

    float b = 1.0f - e;
    float discriminant = b * b + 4.0f * e * thrust;
    return (-b + sqrtf(discriminant)) / (2.0f * e);
}

float LAT_ThrustToPWM::get_duty_cycle(float duty_uncompensated, float battery_voltage)
{
    // At V_max, duty_uncompensated gives correct thrust
    // At lower voltage, need higher duty to get same thrust
    // duty_compensated = duty_uncompensated * (V_max / V_battery)

    if (battery_voltage < 0.1f) {
        battery_voltage = LAT_BATTERY_VOLTAGE_MAX;
    }
    float v_ratio = LAT_BATTERY_VOLTAGE_MAX / battery_voltage;

    // Clamp ratio to avoid extreme values
    float v_ratio_max = LAT_BATTERY_VOLTAGE_MAX / LAT_BATTERY_VOLTAGE_MIN;
    v_ratio = (v_ratio < 1.0f) ? 1.0f : (v_ratio > v_ratio_max) ? v_ratio_max : v_ratio;

    float duty = duty_uncompensated * v_ratio;

    // Clamp to [0, 1]
    return (duty < 0.0f) ? 0.0f : (duty > 1.0f) ? 1.0f : duty;
}

uint16_t LAT_ThrustToPWM::get_pwm_from_duty(float duty_scaled)
{
    // Map duty (0-1) to PWM range
    float pwm_f = LAT_ZERO_PWM_SIGNAL + duty_scaled * (LAT_FULL_PWM_SIGNAL - LAT_ZERO_PWM_SIGNAL);

    // Clamp and convert to integer
    if (pwm_f < LAT_ZERO_PWM_SIGNAL) pwm_f = LAT_ZERO_PWM_SIGNAL;
    if (pwm_f > LAT_FULL_PWM_SIGNAL) pwm_f = LAT_FULL_PWM_SIGNAL;

    return (uint16_t)(pwm_f + 0.5f);
}
