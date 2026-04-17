#include "Copter.h"
#include <LAT_Control/LAT_InputShaper.h>
#include <LAT_Control/LAT_AttitudeControl.h>
#include <LAT_Control/LAT_MotorMixer.h>
#include <LAT_Control/LAT_RateControl.h>
#include <LAT_Control/LAT_ThrustToPWM.h>

#if MODE_LAT_CUSTOM_ENABLED
int latc_count = 0;

// init - initialise LAT_Custom controller
bool ModeLATCustom::init(bool ignore_checks)
{
    Quaternion body_quat;
    if (ahrs.get_quaternion(body_quat)) {
        _attitude_ctrl.reset(body_quat);
    }
    _rate_ctrl.reset();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Yo yo -> Lat Custom mode flight");
    return true;
}

// run - runs the LAT_Custom controller
// should be called at 100hz or more
void ModeLATCustom::run()
{

    // Skip if dt is zero (first call / timing not ready)
    if (is_zero(G_Dt)) {
        return;
    }

    // Spool state safety
    if (_input_shaper.get_throttle() < LAT_THROTTLE_IDLE_THRESHOLD) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    }

    // Reset integrators and attitude targets while throttle is below idle threshold
    if (_input_shaper.get_throttle() < LAT_THROTTLE_IDLE_THRESHOLD) {
        Quaternion body_quat;
        if (ahrs.get_quaternion(body_quat)) {
            _attitude_ctrl.reset(body_quat);
        }
        _rate_ctrl.reset();
    }

    // Input shaping: raw RC → desired attitude targets
    _input_shaper.update(
        copter.channel_roll->get_radio_in(),
        copter.channel_pitch->get_radio_in(),
        copter.channel_yaw->get_radio_in(),
        copter.channel_throttle->get_radio_in()
    );

    // Attitude control: desired angles → desired body-frame rates
    Quaternion body_quat;
    if (!ahrs.get_quaternion(body_quat)) {
        return;
    }
    const Vector3f &gyro = ahrs.get_gyro_latest();

    _attitude_ctrl.update(
        _input_shaper.get_roll_rad(),
        _input_shaper.get_pitch_rad(),
        _input_shaper.get_yaw_rate_rads(),
        body_quat,
        gyro.x, gyro.y, gyro.z,
        G_Dt
    );

    // Rate control: desired rates → normalized torque (with limit flags from mixer)
    _rate_ctrl.update(
        _attitude_ctrl.get_des_rate_roll(),
        _attitude_ctrl.get_des_rate_pitch(),
        _attitude_ctrl.get_des_rate_yaw(),
        gyro.x, gyro.y, gyro.z,
        _mixer.get_limit_roll(), _mixer.get_limit_pitch(), _mixer.get_limit_yaw(),
        G_Dt
    );

    // Motor mixer: torque + throttle → per-motor normalized thrust
    float batt_v = AP::battery().voltage_resting_estimate();
    _mixer.update(
        _input_shaper.get_throttle(),
        _rate_ctrl.get_des_roll_torque(),
        _rate_ctrl.get_des_pitch_torque(),
        _rate_ctrl.get_des_yaw_torque(),
        batt_v,
        G_Dt
    );

    // Thrust to PWM: normalized thrust → PWM signals
    float motor_thrust[4] = {
        _mixer.get_motor_output(0),
        _mixer.get_motor_output(1),
        _mixer.get_motor_output(2),
        _mixer.get_motor_output(3)
    };
    _thrust_to_pwm.update(motor_thrust, batt_v);

    // DataFlash logging at ~40Hz (every 10th call at 400Hz loop)
    static uint8_t log_counter = 0;
    if (++log_counter >= 10) {
        log_counter = 0;
        const uint64_t now = AP_HAL::micros64();

        // @LoggerMessage: LAT1
        // @Description: LAT Custom inputs and rates
        // @Field: TimeUS: Time since system startup
        // @Field: DR: Desired roll angle (rad)
        // @Field: DP: Desired pitch angle (rad)
        // @Field: DY: Desired yaw rate (rad/s)
        // @Field: Thr: Throttle (0-1)
        // @Field: RR: Desired rate roll (rad/s)
        // @Field: RP: Desired rate pitch (rad/s)
        // @Field: RY: Desired rate yaw (rad/s)
        // @Field: TR: Roll torque
        // @Field: TP: Pitch torque
        // @Field: TY: Yaw torque
        AP::logger().WriteStreaming("LAT1",
            "TimeUS,DR,DP,DY,Thr,RR,RP,RY,TR,TP,TY",
            "s----------",
            "F----------",
            "Qffffffffff",
            now,
            degrees(_input_shaper.get_roll_rad()),
            degrees(_input_shaper.get_pitch_rad()),
            degrees(_input_shaper.get_yaw_rate_rads()),
            _input_shaper.get_throttle(),
            _attitude_ctrl.get_des_rate_roll(),
            _attitude_ctrl.get_des_rate_pitch(),
            _attitude_ctrl.get_des_rate_yaw(),
            _rate_ctrl.get_des_roll_torque(),
            _rate_ctrl.get_des_pitch_torque(),
            _rate_ctrl.get_des_yaw_torque());

        // @LoggerMessage: LAT2
        // @Description: LAT Custom motor outputs
        // @Field: TimeUS: Time since system startup
        // @Field: M0: Motor 0 output
        // @Field: M1: Motor 1 output
        // @Field: M2: Motor 2 output
        // @Field: M3: Motor 3 output
        // @Field: P0: PWM motor 0
        // @Field: P1: PWM motor 1
        // @Field: P2: PWM motor 2
        // @Field: P3: PWM motor 3
        AP::logger().WriteStreaming("LAT2",
            "TimeUS,M0,M1,M2,M3,P0,P1,P2,P3",
            "s--------",
            "F--------",
            "QffffHHHH",
            now,
            _mixer.get_motor_output(0),
            _mixer.get_motor_output(1),
            _mixer.get_motor_output(2),
            _mixer.get_motor_output(3),
            _thrust_to_pwm.get_pwm(0),
            _thrust_to_pwm.get_pwm(1),
            _thrust_to_pwm.get_pwm(2),
            _thrust_to_pwm.get_pwm(3));

        // Extract actual body pitch from the quaternion used by attitude controller
        float bq_roll, bq_pitch, bq_yaw;
        _attitude_ctrl.get_body_quat().to_euler(bq_roll, bq_pitch, bq_yaw);

        // @LoggerMessage: LATA
        // @Description: LAT Custom attitude control pitch debug
        // @Field: TimeUS: Time since system startup
        // @Field: DP: Desired pitch input (deg)
        // @Field: TP: Target pitch (deg) — smoothed target tracked internally
        // @Field: BP: Actual body pitch (deg) — from quaternion used in calculations
        // @Field: TRP: Target rate pitch body-frame (deg/s)
        // @Field: AEP: Angle error pitch (deg)
        // @Field: RP: Rate pitch from sqrt controller (deg/s) — before feedforward
        // @Field: DRP: Desired rate pitch (deg/s) — after feedforward, goes to rate ctrl
        AP::logger().WriteStreaming("LATA",
            "TimeUS,DP,TP,BP,TRP,AEP,RP,DRP",
            "s-------",
            "F-------",
            "Qfffffff",
            now,
            degrees(_attitude_ctrl.get_last_des_pitch()),
            degrees(_attitude_ctrl.get_target_pitch()),
            degrees(bq_pitch),
            degrees(_attitude_ctrl.get_target_rate_pitch_bf()),
            degrees(_attitude_ctrl.get_angle_error_pitch()),
            degrees(_attitude_ctrl.get_rate_pitch_sqrt()),
            degrees(_attitude_ctrl.get_des_rate_pitch()));
    }
}

// exit - called when leaving LAT_Custom mode
void ModeLATCustom::exit()
{
}

// output_to_motors - bypass the default motor mixer
// we command motors directly via rc_write() in run()
void ModeLATCustom::output_to_motors()
{
    const int16_t pwm_min = motors->get_pwm_output_min();

    if (!motors->armed()) {
        // Not armed — motors off
        for (uint8_t i = 0; i < 4; i++) {
            motors->rc_write(i, pwm_min);
        }
    } else if (_input_shaper.get_throttle() < LAT_THROTTLE_IDLE_THRESHOLD) {
        // Armed but throttle below threshold — spin at idle (~10% of range)
        const int16_t pwm_max = motors->get_pwm_output_max();
        const int16_t idle_pwm = pwm_min + (pwm_max - pwm_min) / 10;
        for (uint8_t i = 0; i < 4; i++) {
            motors->rc_write(i, idle_pwm);
        }
    } else {
        // Armed and throttle up — write computed PWM
        for (uint8_t i = 0; i < 4; i++) {
            motors->rc_write(i, _thrust_to_pwm.get_pwm(i));
        }
    }
}

#endif
