# LAT Custom Flight Controller — Master Plan

## Goal
Build a custom attitude-control + motor-mixer pipeline inside ArduCopter's LAT_CUSTOM mode (mode 29), validate end-to-end in SITL, then fly on real hardware. This is the stepping stone to porting the full control system onto an FPrime-based flight controller.

---

## Phase 1: Environment & Pipeline Setup
> Get the full RC → SITL → Mission Planner → Fly loop working with stock ArduPilot first.

- [x] **1.1 Build ArduCopter SITL**
  - `./waf configure --board sitl && ./waf copter`
  - Binary: `build/sitl/bin/arducopter`

- [x] **1.2 Launch SITL and connect Mission Planner**
  - `Tools/autotest/sim_vehicle.py -v ArduCopter --no-mavproxy --out=udp:127.0.0.1:14550`
  - Connect MP via TCP → 127.0.0.1:5760 (or UDP 14550)
  - Verify HUD, map, telemetry are live

- [x] **1.3 RC input working in SITL**
  - Joystick/RC connected and mapped in MP (Setup → Joystick)
  - Verify `ch1in`–`ch4in` in Status tab respond to stick movement
  - Alternative: MAVProxy `rc` commands if joystick problematic

- [x] **1.4 Fly in Stabilize mode**
  - Set mode STABILIZE, arm, raise throttle, hover
  - Practice basic roll/pitch/yaw/throttle
  - Verify stable flight, responsive controls

- [x] **1.5 Fly in other stock modes**
  - ALT_HOLD: throttle stick → climb rate, altitude held
  - LOITER: full position hold (GPS simulated in SITL)
  - Get comfortable with mode switching mid-flight

- [x] **1.6 Verify custom mode exists**
  - Switch to mode 29 (LAT_CUSTOM) from MP or MAVProxy (`mode 29`)
  - Confirm mode is accepted (no rejection message)
  - Motors won't do anything yet — that's expected

---

## Phase 2: Custom Mode Infrastructure
> Wire up the custom mode's motor bypass, logging, and debug tools.

- [x] **2.1 Verify output_to_motors() override works**
  - In `run()`, write a fixed PWM (e.g. 1150) to all 4 motors via `motors->rc_write(i, 1150)`
  - Arm in STABILIZE, switch to LAT_CUSTOM mid-flight
  - Confirm all 4 motors spin at equal speed, no oscillation from mixer interference
  - Switch back to STABILIZE — confirm normal flight resumes

- [x] **2.2 Add GCS debug messages**
  - Add `GCS_SEND_TEXT(MAV_SEVERITY_INFO, "LATC: ...")` in `run()`
  - Rate-limit to ~2Hz (counter: `if (count++ % 50 == 0)`)
  - Verify messages appear in MP Messages tab

- [x] **2.3 Add DataFlash logging**
  - Add `AP::logger().WriteStreaming("LATC", ...)` in `run()`
  - Log: timestamp, throttle_in, motor_pwm[0–3]
  - Download .bin log after flight, verify "LATC" entries in MP log reviewer
  - Logs saved in: `logs/` directory (relative to SITL working dir)

- [x] **2.4 Handle spool states and safety**
  - Check `motors->armed()` — write min PWM if not armed
  - Check `motors->get_spool_state()` — respect SHUT_DOWN / GROUND_IDLE states
  - Handle throttle-zero: `copter.ap.throttle_zero` → motors to idle
  - Set `motors->set_desired_spool_state()` appropriately

---

## Phase 3: Input Shaping
> Read RC sticks and convert to desired attitude targets for the control loop.

- [x] **3.1 Read raw RC inputs**
  - `channel_roll->get_control_in()` → -4500 to +4500
  - `channel_pitch->get_control_in()` → -4500 to +4500
  - `channel_yaw->get_control_in()` → -4500 to +4500
  - `channel_throttle->get_control_in()` → 0 to 1000
  - Log all raw values, verify they match stick movements

- [x] **3.2 Convert to desired angles and rates**
  - Roll/Pitch: stick → desired lean angle (radians)
    - Simple linear: `desired_roll = (stick / 4500.0) * ANGLE_MAX_RAD`
    - Or use ArduPilot's: `get_pilot_desired_lean_angles_rad()` for reference
    - ANGLE_MAX default: 30° (0.524 rad)
  - Yaw: stick → desired yaw rate (rad/s)
    - `desired_yaw_rate = (stick / 4500.0) * MAX_YAW_RATE_RADS`
  - Throttle: `get_pilot_desired_throttle()` → 0.0 to 1.0

- [x] **3.3 Add expo / deadzone (optional, later)**
  - Deadzone: ignore stick values < 5% around center
  - Expo curve: `output = input^3` for smoother center response
  - Not critical for initial testing — linear mapping works first

- [x] **3.4 Verify input shaping**
  - Log desired_roll, desired_pitch, desired_yaw_rate, throttle
  - Move sticks to known positions, confirm logged values match expected
  - Full stick deflection should give ±ANGLE_MAX

---

## Phase 4: Basic Attitude Control — Draft 1
> Get a simple PID working on all 3 axes. Goal is to validate the pipeline, not perfect tuning.

- [x] **4.1 Read sensor state**
  - Current attitude: `ahrs.roll`, `ahrs.pitch`, `ahrs.yaw` (radians)
  - Angular rates: `ahrs.get_gyro()` → Vector3f (x=roll_rate, y=pitch_rate, z=yaw_rate) in rad/s
  - Verify these update correctly in logs

- [x] **4.2 Implement single-axis PID (roll only first)**
  - Error = desired_roll - actual_roll
  - P term: `Kp * error`
  - D term: `Kd * (-roll_rate)` (derivative on measurement, not error)
  - I term: `Ki * integral(error * dt)` with anti-windup clamp
  - Output: roll_correction (normalized, ±1.0 range)
  - Start with very conservative gains: Kp=0.5, Ki=0.0, Kd=0.05

- [x] **4.3 Test roll-only control**
  - Motor mixing for roll only: right motors +correction, left motors -correction
  - Pitch and yaw uncontrolled (vehicle will drift — that's OK)
  - Test: does vehicle hold level on roll axis? Does stick input cause roll?
  - Tune P up until slight oscillation, back off 30%

- [x] **4.4 Extend to pitch axis**
  - Same PID structure, same initial gains
  - Mixing: front motors +correction, rear motors -correction
  - Test: vehicle should hold level on both roll and pitch

- [x] **4.5 Add yaw axis**
  - Yaw is rate-mode: error = desired_yaw_rate - actual_yaw_rate
  - Mixing: CW motors +correction, CCW motors -correction
  - Yaw gains typically: Kp=0.3, Ki=0.01, Kd=0.0 (no D on yaw initially)

- [x] **4.6 Verify no interference with ArduPilot's controller**
  - Switch STABILIZE → LAT_CUSTOM → STABILIZE mid-flight
  - Confirm smooth transitions both ways
  - Confirm ArduPilot's PID integrators reset properly on mode switch

---

## Phase 5: Motor Mixer
> Combine attitude corrections with throttle into per-motor commands.

- [x] **5.1 Implement Quad X mixing matrix**
  ```
  Motor 0 (front-right, CCW): T + roll + pitch - yaw
  Motor 1 (rear-right,  CCW): T + roll - pitch + yaw
  Motor 2 (rear-left,   CW):  T - roll - pitch - yaw
  Motor 3 (front-left,  CW):  T - roll + pitch + yaw
  ```
  - Verify signs match ArduPilot's: `_roll_factor`, `_pitch_factor`, `_yaw_factor`
  - Reference: `AP_MotorsMatrix.cpp:592-601` (Quad X setup)

- [x] **5.2 Output scaling and clamping**
  - Convert normalized motor command (0.0–1.0) to PWM:
    `pwm = pwm_min + command * (pwm_max - pwm_min)`
  - `pwm_min` = `motors->get_pwm_output_min()` (typically 1000)
  - `pwm_max` = `motors->get_pwm_output_max()` (typically 2000)
  - Clamp: `constrain_int16(pwm, pwm_min, pwm_max)`

- [x] **5.3 Motor saturation handling**
  - If any motor exceeds 1.0 or goes below 0.0 after mixing:
    - Option A: Simple clamp (easiest, loses attitude authority at extremes)
    - Option B: Scale all corrections proportionally to fit in range
  - Start with Option A, upgrade to B if needed

- [x] **5.4 Log per-motor outputs**
  - Log both pre-clamp and post-clamp values to detect saturation
  - Log which motors are saturating and how often

---

## Phase 6: Attitude Control — Detailed Tuning
> Refine the PID controller for stable, responsive flight.

- [x] **6.1 Cascaded control (angle → rate → output)**
  - Outer loop: angle error → desired angular rate (P-only or PI)
  - Inner loop: rate error → motor torque command (PID)
  - ArduPilot defaults for reference:
    - Angle P: 4.5 (all axes)
    - Rate PID (roll/pitch): P=0.135, I=0.135, D=0.0036
    - Rate PID (yaw): P=0.18, I=0.018, D=0.0
  - Start at ~50% of ArduPilot values

- [x] **6.2 Add feedforward**
  - When pilot commands a rate change, feed it directly to rate loop
  - Reduces lag in response to stick inputs
  - `rate_target = angle_P * angle_error + stick_rate_feedforward`

- [x] **6.3 Filter gyro data**
  - Raw gyro is noisy → D term will be noisy
  - Add low-pass filter on gyro: 20Hz cutoff (ArduPilot default)
  - Or filter the D term output directly

- [x] **6.4 Anti-windup on I term**
  - Clamp integral to ±I_MAX (ArduPilot uses 0.5)
  - Reset integrator when disarmed or on mode switch
  - Consider leaky integrator for slow decay

- [x] **6.5 Systematic tuning in SITL**
  - Tune one axis at a time (constrain others)
  - Order: inner rate loop first, then outer angle loop
  - For each axis:
    1. Set I=0, D=0. Increase P until oscillation, back off 30%
    2. Add D until high-freq oscillation dampened
    3. Add I to eliminate steady-state error
  - Use DataFlash logs to analyze step response, overshoot, settling time
  - Compare with ArduPilot's Stabilize mode as benchmark

---

## Phase 7: End-to-End SITL Flight Testing
> Comprehensive testing before hardware.

- [x] **7.1 Normal flight envelope**
  - Hover stability (hands-off, check drift)
  - Gentle maneuvers: slow rolls, pitches, yaw turns
  - Aggressive maneuvers: quick stick inputs, direction reversals
  - Throttle range: ground idle → hover → 80% throttle

- [x] **7.2 Disturbance rejection**
  - Simulated wind: `param set SIM_WIND_SPD 5` (5 m/s)
  - Increase to 10 m/s — vehicle should still hold attitude
  - Gusts: `param set SIM_WIND_SPD_MAX 15` with turbulence

- [x] **7.3 Mode switching stress test**
  - STABILIZE → LAT_CUSTOM → STABILIZE (repeat 10x)
  - Switch during hover, during maneuver, during descent
  - Verify no transients, spikes, or crashes on switch

- [x] **7.4 Edge cases**
  - Motor saturation: full throttle + full stick
  - Zero throttle: motors should go to idle, not negative
  - RC failsafe: disconnect RC → what happens? (should disarm or land)
  - Rapid arm/disarm cycles

- [x] **7.5 Long-duration hover**
  - 5+ minute hover — check for integrator drift, thermal effects in sim
  - Monitor all PID terms over time for stability

- [x] **7.6 Logging analysis**
  - Compare LAT_CUSTOM vs STABILIZE logs side by side
  - Check: attitude tracking error, response time, oscillation frequency
  - Identify any remaining issues before hardware

---

## Phase 8: Hardware Preparation
> Understand what changes for real flight and prepare the build.

- [ ] **8.1 Select and configure flight controller board**
  - Common targets: CubeOrange, Pixhawk6X, etc.
  - Build: `./waf configure --board CubeOrange && ./waf copter`
  - hwdef files: `libraries/AP_HAL_ChibiOS/hwdef/<board>/hwdef.dat`

- [ ] **8.2 Understand SITL vs hardware differences**
  - Motor output: SITL writes to simulated PWM, hardware writes to real ESCs
  - `rc_write()` path is the same — goes through SRV_Channels → HAL RCOutput
  - Sensor noise is higher on real hardware (gyro, accel)
  - Timing: SITL runs at simulated time, hardware at real-time
  - Battery voltage affects thrust (thrust linearization matters more)

- [ ] **8.3 Add tunable parameters**
  - Register custom parameters in ArduPilot's parameter system
  - PID gains (P, I, D for roll, pitch, yaw — both angle and rate loops)
  - ANGLE_MAX, MAX_YAW_RATE, deadzone, expo
  - Allows tuning via Mission Planner without rebuilding firmware
  - Reference: `ArduCopter/Parameters.h` and `Parameters.cpp`

- [ ] **8.4 Safety for hardware flight**
  - Implement motor kill switch (RC aux channel → instant disarm)
  - Add failsafe: if no RC for 1 second → cut motors (or switch to STABILIZE)
  - PWM output limits hardcoded as backstop (never exceed max, never below min)
  - Pre-arm checks: verify all sensors, RC, battery before allowing arm
  - Tether the drone for first real flights

- [ ] **8.5 Flash firmware to board**
  - Upload via Mission Planner or `waf upload --upload-port <port>`
  - Verify custom mode appears in mode list
  - Test RC input, sensor readings, motor output on bench (props off)

---

## Phase 9: Hardware Flight Testing
> First real flights with the custom controller.

- [ ] **9.1 Bench testing (props OFF)**
  - Arm in LAT_CUSTOM, move sticks, verify correct motor response
  - Check motor direction: each motor spins correctly per Quad X layout
  - Verify logging works on hardware
  - Verify mode switching works

- [ ] **9.2 Tethered flight**
  - Secure drone with tether allowing ~1m movement
  - Arm in STABILIZE first, verify stable hover
  - Switch to LAT_CUSTOM — observe behavior
  - If unstable: switch back to STABILIZE immediately
  - Iterate on gains

- [ ] **9.3 Free flight — conservative**
  - Open area, no wind, low altitude (1–2m)
  - Hover only, no aggressive maneuvers
  - Have a spotter with kill switch
  - Keep STABILIZE as immediate fallback mode

- [ ] **9.4 Progressive envelope expansion**
  - Gradually increase maneuver aggressiveness
  - Test in light wind, then moderate wind
  - Increase altitude gradually
  - Log everything, analyze after each session

---

## Phase 10: Final Tuning, Logging & Validation
> Polish the controller and prepare for FPrime port.

- [ ] **10.1 Fine-tune PID gains on hardware**
  - Hardware has real sensor noise, vibration, latency
  - SITL gains are starting point — expect to re-tune
  - Use systematic approach: rate loop first, then angle loop

- [ ] **10.2 Comprehensive logging**
  - Ensure all control variables are logged: inputs, errors, PID terms, outputs
  - Add battery voltage, loop timing, CPU load
  - Create standard log analysis script/procedure

- [ ] **10.3 Performance benchmarking**
  - Measure: attitude tracking error (RMS), response time, overshoot
  - Compare custom mode vs ArduPilot Stabilize on same vehicle
  - Document performance metrics

- [ ] **10.4 Document control architecture**
  - Block diagram: RC → input shaping → angle PID → rate PID → mixer → motors
  - All gain values and their units
  - Sensor interfaces and data formats
  - This becomes the spec for FPrime port

- [ ] **10.5 Identify FPrime port requirements**
  - What sensor interfaces are needed (IMU, RC, barometer)
  - What output interfaces (PWM to ESCs)
  - Control loop timing requirements (400Hz+ for rate loop)
  - What can be reused vs what must be rewritten

---

## Key Files

| File | Purpose |
|------|---------|
| `ArduCopter/mode_lat_custom.cpp` | All custom control logic |
| `ArduCopter/mode.h` | ModeLATCustom class (member variables, declarations) |
| `ArduCopter/mode_stabilize.cpp` | Reference: stock stabilize mode |
| `libraries/AC_AttitudeControl/AC_AttitudeControl.cpp` | Reference: attitude controller |
| `libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.h` | Reference: rate PID defaults |
| `libraries/AP_Motors/AP_MotorsMatrix.cpp` | Reference: motor mixer, Quad X setup |
| `libraries/AP_Math/control.cpp:806-826` | Reference: RC input shaping math |
| `ArduCopter/Parameters.h` / `Parameters.cpp` | Custom parameter registration |

## Key APIs

| API | What it gives | Range |
|-----|--------------|-------|
| `channel_roll->get_control_in()` | Raw roll stick | -4500 to +4500 |
| `channel_throttle->get_control_in()` | Raw throttle stick | 0 to 1000 |
| `get_pilot_desired_throttle()` | Normalized throttle | 0.0 to 1.0 |
| `ahrs.roll`, `ahrs.pitch`, `ahrs.yaw` | Current attitude | radians |
| `ahrs.get_gyro()` | Angular rates (x,y,z) | rad/s |
| `motors->rc_write(ch, pwm)` | Write motor output | 1000–2000 PWM |
| `motors->get_pwm_output_min/max()` | PWM range | typically 1000/2000 |
| `motors->armed()` | Arm state | bool |
| `motors->get_spool_state()` | Motor spool state | enum |
| `GCS_SEND_TEXT(severity, fmt, ...)` | Debug to MP messages | — |
| `AP::logger().WriteStreaming(...)` | DataFlash log entry | — |
