DITS pilmotors Firmware & Tied-Down Bench Guide
================================================

Scope
-----
`px4_fmu-v6x_pilmotors` is the tied-down bench motor-output firmware.
`px4_fmu-v6x_pil` remains simulation-only and untouched (no motor output, no BMS driver).

1. Build & Flash Firmware
-------------------------
1. In DITS Stage 4A, flip the two-pole confirmation slider to "Props Off / Drone Tied Down"
   (or select `px4_fmu-v6x_pilmotors` in FMU Build Variant) and click "Make FMU Firmware".
2. Artifact output:
   `DigitalTwinApp/dits/resources/px4_build/px4_fmu-v6x_pilmotors/px4_fmu-v6x_pilmotors.px4`
   Sidecar hash file: `px4_fmu-v6x_pilmotors.px4.sha256` (`AE352_BUILD_HASH`).
3. Click "Export .px4 for QGC · PIL + Motors" and flash via QGroundControl (or DITS flasher).

2. Enable / Verify Parameters in QGroundControl
-----------------------------------------------
In QGroundControl -> Vehicle Setup -> Parameters -> group `DITS`:

Motor output & ESC calibration (`pilmotors` only):
- `DITS_OUT_EN`: `1` (default in `pilmotors` = publish `actuator_motors` whenever DITS host or FrSky Ch8 arms; `0` = emergency software mute / always NaN).
- `DITS_OUT_MAX`: `1.0` (default = full 0..1 controller throttle range; lower to e.g. `0.30` for reduced-thrust bench checks).
- `DITS_ESC_SCL1`..`DITS_ESC_SCL12`: `1.0` (per-motor ESC throttle scale `s_i`; output is `min(throttle_i / s_i, 1.0)` capped by `DITS_OUT_MAX`).

If upgrading from an older `pilmotors` flash where parameters were manually saved in FRAM, run in QGC MAVLink Shell:
  param reset DITS_OUT_EN DITS_OUT_MAX
and verify `DITS_OUT_EN = 1`, `SYS_HITL = 0`, `RC_MAP_ARM_SW = 0`.

Controller tuning parameters (always editable live under QGC Parameters -> `DITS`):
- `DITS_ALP_ROLL`, `DITS_ALP_PTCH`, `DITS_ALP_YAW`, `DITS_ALP_ALT` (default `0.5`, range `0.0..1.0`)
- `DITS_XY_MAX` (default `3.0` m/s), `DITS_CLIMB_MAX` (default `1.409521` m/s), `DITS_YAW_MAX` (default `31.8018` deg/s)
- `DITS_TILT_MAX` (default `25.0` deg)
- `DITS_AUTOLAND_V` (default `36.0` V; `0` disables), `DITS_BMS_SRC` (`0`=PIL packet, `1`=optional Ennoid BMS on TELEM1, `2`=PX4 Power Module `battery_status`), `DITS_PROF_SRC` (`0`=built-in, `1`=`/fs/microsd/ae352/profile.bin`)

Boot circuit breakers & commander bench overrides (applied automatically ONLY on `pilmotors` at boot):
- `CBRK_IO_SAFETY = 22027` (disables physical safety switch requirement)
- `CBRK_USB_CHK = 197848` (allows arming with USB connected)
- `CBRK_SUPPLY_CHK = 894281` (allows arming without Ennoid BMS / battery check)
- `CBRK_FLIGHTTERM = 121212`, `FD_FAIL_R = 0`, `FD_FAIL_P = 0`
- `COM_DISARM_PRFLT = -1`, `COM_DISARM_LAND = -1`, `COM_SPOOLUP_TIME = 0`, `COM_FLTMODE_BOOT = 0`
- `COM_ARM_HFLT_CHK = 0`, `COM_ARM_BAT_MIN = -1`, `COM_ARM_CHK_ESCS = 0`, `COM_ARM_MAG_STR = 0`, `COM_ARM_WO_GPS = 1`

3. QGC Actuator Pin Mapping & Props-Off Check
---------------------------------------------
Do initial pin/direction verification in QGC Actuators tab with propellers REMOVED:
- For PWM / OneShot ESCs on MAIN 1-8 (PX4IO):
  * `PWM_MAIN_FUNC1`..`PWM_MAIN_FUNC8` = `101`..`108` (`Motor 1`..`Motor 8`)
  * `PWM_MAIN_TIM0` (MAIN 1-2), `PWM_MAIN_TIM1` (MAIN 3-4), `PWM_MAIN_TIM2` (MAIN 5-8) = `400` (PWM 400 Hz) or `-1` (OneShot)
  * Configure `PWM_MAIN_DIS1..8` (disarmed, e.g. `1000`), `PWM_MAIN_MIN1..8`, `PWM_MAIN_MAX1..8`
  * Reboot Pixhawk if any `PWM_MAIN_TIM*` parameter changed.
- For DShot ESCs (PX4IO MAIN does not support DShot; use FMU AUX 1-8):
  * `PWM_AUX_FUNC1`..`PWM_AUX_FUNC8` = `101`..`108`
  * `PWM_AUX_TIM0` (AUX 1-4) / `PWM_AUX_TIM1` (AUX 5-8) = `-3` (DShot600), `-4` (DShot300), or `-5` (DShot150), then reboot.
- Use QGC Actuators test sliders (props off) to verify each motor ID and spin direction.

4. Running Keyboard, FrSky Ch8, and M1-M14 Missions in DITS
-----------------------------------------------------------
1. Connect 3.3 V FTDI adapter to Pixhawk TELEM2 (`/dev/ttyS4`, 921600 baud).
2. `dits` auto-starts at boot (`rc.board_extras`) so all `DITS_*` parameters are immediately visible in QGC. In QGC MAVLink Shell, run:
     dits status
   to confirm `DITS_OUT_EN=1`, `safety_off=1`, and matching `Controller build SHA-256`.
3. In DITS Stage 4A:
   - Set the two-pole confirmation slider to "Props Off / Drone Tied Down".
   - Select Control Source:
     * `Keyboard (WASD/Arrows)`: Space / Arm button arms & spins motors immediately.
     * `FrSky RC (Pixhawk input_rc)`: Hold FrSky Ch8 (>1650 us for 1 s) to toggle arm/disarm on both DITS and Pixhawk.
     * `Mission Replay (M1-M14 / T00-T10)`: Select `M1`..`M14` and click "Run / Replay PIL (Ghost On)" to run live 100 Hz PIL with Arm/Pause/E-Stop control.
   - Disarm, E-Stop, host pause/stop (>50 ms stale), or `DITS_OUT_EN=0` immediately drives `actuator_motors` to `NaN` (`PWM_*_DISn`) and disarms `commander`.
4. Open Screen `4B` at any time to confirm live PX4 uORB telemetry (`dits_control_log`, `actuator_motors`, `battery_status`) streaming in the 6 right-hand plots (or inspect an offline `.ulg` log when no live stream is active).

5. Important Note on Wireless / Untethered Flight
-------------------------------------------------
`pilmotors` is a **processor-in-the-loop (PIL)** bench firmware, NOT an onboard flight autopilot:
- PX4's `mc_pos_control`, `mc_att_control`, `mc_rate_control`, and `control_allocator` are stopped on boot and at `dits start`.
- `dits` computes rotor throttles solely from the **host-simulated** state sent over TELEM2 (`Step`/`StepRC`), NOT from PX4's physical IMU/EKF2/GPS sensors.
- Going wireless on a battery with QGC wireless telemetry still works on a bench/tethered rig ONLY if TELEM2 also stays connected to the DITS host simulator (and even then, it closes the loop on the Python simulated plant, not real aircraft sensors).
- For real untethered flight using onboard IMU/EKF2/GPS, a separate onboard flight architecture (with `mc_*` or onboard sensor-driven controller and standard PX4 arming/failsafe checks restored) is required.
