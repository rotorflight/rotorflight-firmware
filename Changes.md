# Changes in Rotorflight Firmware

This file is collecting the changes in the firmware that are affecting
the APIs or flight performance.

# 4.7.0

## Features

- PID gains blended on in-flight profile switches: new CLI settings `gov_profile_blend` (`ON` default blends the gains, `OFF` switches them at once as before) and `gov_profile_blend_time` (2–100, in 0.1 s, default 30). While the Rotorflight governor is controlling the headspeed with a good RPM signal, the blend follows the headspeed; otherwise (e.g. governor suspend, throttle hold, autorotation, external governor), or if the headspeed changes by less than 5%, it runs over `gov_profile_blend_time`. A blend takes at least 0.2 s and at most 10 s. Profiles with different `pid_mode` still switch at once. New debug mode `PROFILE_BLEND`, and a `gov_profile_blend` blackbox header line (`PG_GOVERNOR_CONFIG` version bumped: the first start after the update resets all settings to defaults, not only the governor's, so back them up first) (#586)
- Collective blended on in-flight rate profile switches: new CLI setting `gov_profile_blend_collective` (`ON` default, `OFF` steps it as before). `ON` moves the collective pitch from the old profile's curve to the new one instead of stepping it. While a PID profile blend runs it follows that blend, otherwise it runs over `gov_profile_blend_time`. Cyclic and yaw rates still switch at once. Blend progress is in `SETPOINT` debug value 6 with `debug_axis` set to collective. The `gov_profile_blend` blackbox header line gets a third field
- FBUS and F.Port2 speed detected: `serialrx_provider` `FBUS` and `FPORT2` both find the receiver's speed (460800 or 115200) and keep it once good frames arrive
- FBUS/S.Port sensor readings over MSP: new read-only `MSP2_GET_FBUS_SENSORS_STATUS` (0x5F15) returns the latest decoded GPS, current (FAS), cells (FLVSS), ESC/RPM sensor and XACT servo values; each block starts with a flags byte, 0 meaning nothing fresh in the last second
- F.Bus master speed selectable in the CLI: `fbus_master_baud_fast` (default `ON`, 460800); `OFF` runs at 115200 with the frame rate capped at 150 Hz (`PG_DRIVER_FBUS_MASTER_CONFIG` version bumped)
- Spektrum SRXL2 ESC support: new motor protocol, ESC telemetry protocol and serial function (#421, #489)
- Spektrum full size receivers (e.g. AR6610T) supported; requires `srxl2_unit_id = 0` (#486)
- Spektrum bind supports pin swap; initial bind glitch fixed (#496)
- FrSky RPM and temperature sensor via FBUS/S.Port (#461)
- XDFLY/ZTW/OMPHOBBY ESC telemetry works in both half duplex (bidirectional) and receive-only mode (#478)
- Alternative takeoff detection based on stick response and Z-acceleration (#480)
- Separate angle limit for Horizon mode (#479)
- Speed-dependent cyclic I-term decay to prevent wind-up on cyclic input (#457)
- Deadband on continuous adjustment channels stops values from toggling on pot noise (#507)
- CMS compiled out on all targets (#492)
- GHOST, RX_PPM and RX_PARALLEL_PWM removed from unified targets to free flash (#514)
- Tune advisor: in-flight rate-loop statistics per axis over MSP, for tuning advice on the radio (#523)
- FrSky XACT servo programming over the F.Bus master link, ported from WingFlight (#518)
- AUX channel names: up to 12 characters per AUX channel, to note what a switch is for; CLI `auxname <channel> <name>` (channel 1 is AUX1, `-` clears), kept by `diff` and `dump`
- Goosky ESC telemetry protocol: `esc_sensor_protocol = GOOSKY` (16), an alias for `BLHELI32` since Goosky ESCs run AM32 firmware
- New `SYSTEM_STATUS` (120; S.Port `0x5140`, CRSF `0x1230`) and `SYSTEM_CONFIG` (121; S.Port `0x5141`, CRSF `0x1231`) telemetry sensors pack FC status, governor and rescue state, profiles, flight mode, the most critical arming disable reason and config flags into two bitfields for radio dashboards; layout in `src/main/telemetry/status.h`. Existing sensors are unchanged. Both are added to the default `telemetry_sensors` (`PG_TELEMETRY_CONFIG` v8)

## Bug Fixes

- DIRECT governor TTA applies only the proportional assist increment; the throttle was doubled whenever TTA was enabled (#487, #567)
- ICM42605 gyro uses the correct ODR (#475)
- Servos are no longer set to midpoint at startup (#466)
- Forwarding of S.Port master sensors fixed (#481)
- FBUS/S.Port current sensor accumulates consumed capacity (#513)
- Bus servo speed limit uses the real frame time; SBUS and F.Bus keep separate state (#515)
- `MSP_COPY_PROFILE` reloads the correct rate profile (#520)
- `MSP_SET_PASSTHROUGH` is answered with an error while armed; it disabled the motors (ESC modes) or blocked the main loop (serial modes)
- `position_alt_source = DEFAULT` uses the GPS altitude: GPS-only boards no longer report an altitude of 0, and the armed baro drift correction against the GPS runs (#548)
- CRSF custom telemetry `GPS_ALTITUDE` (0x1126) is sent in decimetres instead of centimetres (still S16), so it no longer stops at 327.67 m MSL; the range is now ±3276.7 m. Decoders must divide by 10 instead of 100 (#549)
- `serialpassthrough`: dropping DTR now exits the passthrough on all MCUs with the `reset` option (#639), and only switches the pin when a PinIO is given; both keep working after USB re-enumerates
- CRSF sensors GPS reaches the GPS: new `gps_provider = CRSF` (value 4) takes position, speed, course, altitude and satellites from the GPS frame of a sensor on a `CRSF_SENSORS` port; fix from 4 satellites, dropped after `crsf_sensors_timeout_ms` without a frame (#626)
- `crsf_telemetry_link_rate = 0` acts as the default of 250; it stopped all CRSF telemetry and MSP over CRSF
- The accelerometer has to be calibrated again once a change of `align_board_roll`, `align_board_pitch` or `align_board_yaw` takes effect; arming stays disabled (`NO_ACC_CAL`) until it is calibrated. This includes the board auto-align. Stored calibrations stay valid: if the alignment was changed after the last calibration, calibrate once, as the update cannot detect that. Going back to older firmware needs a new calibration, as the last value of `acc_calibration` now depends on the board alignment (#649)
- `gpspassthrough` without a GPS UART (`gps_provider` MSP, FBUS or CRSF, or no GPS port) prints an error instead of crashing the board (#629)
- CLI commands `aux`, `adjfunc`, `serial`, `vtx`, `led` and `color` handle missing arguments instead of reading from a NULL pointer; `aux`, `adjfunc`, `vtx` and `color` refuse a negative index. `flash_erase_sector` without a length erases one sector instead of crashing, and without an address it reports an error
- `MSP_COPY_PROFILE` replies with an error when nothing is copied: a profile index the board does not have, a profile onto itself, or an unknown profile type. These were acknowledged before. A request shorter than three bytes is refused too (#563)
- A setting set back to its value from before an in-flight adjustment is saved again; the save after the disarm left the change detection on the old settings, so the write was skipped and the adjusted value came back (#652)
- BEC temperature (Blackbox `Tbec`, telemetry sensor `BEC_TEMP`, SRXL and SBUS2 ESC telemetry) is only reported when the ESC sends one, otherwise it is 0: Hobbywing V4 showed the capacitor, FLYROTOR the motor and the FrSky RPM sensor its second temperature there. `ESC1_TEMP2` still has these values (#654)
- XDFLY, OMPHOBBY and ZTW ESC telemetry times out like the other ESC protocols: when the ESC stops sending, voltage and current drop to 0 after about 5 seconds instead of keeping the last values (#655)
- `MSP_REBOOT` is answered with an error while armed, on serial ports and over telemetry; it restarted the board and stopped the motor (#644)
- SRXL2 ESC: the handshake no longer fails depending on when the ESC starts, which left the motor without throttle until the next restart. The ESC is now polled until it replies, also after boot. CLI `srxl2esc` shows whether the handshake is complete (#668)
- Saving while an accelerometer calibration runs no longer stores zero trims as a valid calibration, which left the attitude off by the mounting tilt after a restart. `NO_ACC_CAL` is now set until the calibration is finished, also after a restart in between (#663)
- Beeper modes `ACC_CALIBRATION` and `ACC_CALIBRATION_FAIL` removed: nothing has used them since the in-flight accelerometer calibration was dropped. Their bits (10 and 11) in the `MSP_BEEPER_CONFIG` mask stay reserved, the other modes keep theirs, and stored beeper settings are kept. The CLI ignores both names, so older backups can still be restored. `play_sound` numbers from 11 up are two lower (#634)
- No endless restart after a firmware update on a board that still has its untouched default settings: when the stored version of a parameter group had changed, the new defaults were not written and every start reset the board again
- A motor running in reverse (bidirectional tail) stops at once when the motor override ends or the board is disarmed, and ramps up at 25 % per second like forward. It took up to 4 seconds to stop, and started without the ramp (#665)

## Flight Performance

Horizon mode uses a per-axis cubic leveling curve, ramps in over 500ms
on activation, and has its own `horizon_angle_limit` (#479).

Cyclic I-term decay can be scaled with setpoint via `error_decay_gain_cyclic`
(#457). Disabled by default.

Bus servos with a `speed` set previously moved much slower than configured
(about 20x at 50Hz SBUS). They now move at the configured speed (#515).

Motorised tail: TTA now engages where the tail reaches `tail_motor_idle`,
not only below `tail_center_trim`. With idle above trim there was a band
where the tail sat at idle and TTA did not act yet. Setups with trim at or
above idle (including the defaults) are unchanged. Debug mode `TTA` value 0
now shows this demand instead of the raw yaw. The demand is clamped at zero
before `gov_tta_filter`, so with the filter on, TTA no longer starts late
while the filter climbs back from the negative demand of a tail above the
start point. `gov_tta_filter` (Hz) still defaults to 0, which means no filter:
in testing every cutoff delayed TTA more than it smoothed the main throttle.
The demand, and the banking release below, leave out the main rotor inertia
precomp (`yaw_inertia_precomp_gain`). TTA changes the headspeed and the inertia
precomp reacts to that change, so feeding it back into TTA could make the
headspeed oscillate.

New per-profile `gov_tta_threshold` (‰ tail throttle, default 0 = off)
starts TTA above the idle, while the tail keeps control down to
`tail_motor_idle`. Between the two, the tail and the main rotor torque act
together. A value about 10–12 points below the hover tail throttle is a starting point (100–120
for a hover tail throttle of 22%).
It is in the PID profile with `gov_tta_gain` and `gov_tta_limit`, because the
best value depends on the TTA gain and headspeed.

New `tail_motor_lead` (ms, default 0 = off) drops the tail throttle early
when it falls, to offset the tail motor spinning down slower than it spins
up. This reduces overshoot on tail-direction stops. The lead follows the
P, I and F terms of the yaw PID only, so D and B spikes don't drop the tail to
idle, and it takes away at most half of the throttle above `tail_motor_idle`.

New per-profile `gov_use_tta_banking` (default off, electric governor with a
motorised tail). The headspeed TTA adds is held above the governor target
instead of being pulled straight back, and wound down as the yaw stick comes
back from full rate in the TTA direction: held at full rate, and at most
`gov_tta_bank_rate` (% of headspeed per second, default 20) at zero or beyond.
When the tail motor is asked for more than `gov_tta_bank_release` (% tail
throttle, default 50, never below the TTA start point), the held speed is
released as a main throttle cut, so the rotor slowing down helps the tail.
TTA is not added while the release is active.
Lower values release the bank earlier and hold less extra headspeed. Use 50,
or at least 12 points above the hover tail throttle if that is higher (a weak
tail). Lower values gave no clear gain in testing, and in wind the hover tail
demand can rise well above its calm value and trigger the release in a hover. The bank is capped
at `gov_tta_bank_limit` (% of headspeed, default 10) above the target.
Debug mode `TTA` values 4-7 show the bank (rpm), the yaw rate ratio, the release
and the tail motor demand. The Blackbox header has new lines `yaw_tta_threshold`,
`yaw_tta_bank` (banking on/off, limit, rate, release), `tail_motor_idle` and `tail_motor_lead`.

With the electric governor and a motorised tail, TTA (and the banking release) is
now added to the governor P term after `gov_p_limit`, so the P limit only limits
the speed loop. Before, the P limit also capped TTA. Tunes that relied on that cap get
stronger TTA. `gov_tta_limit` now caps the TTA push itself, as in DIRECT mode, so
TTA can raise the headspeed by up to `gov_tta_limit` % above the target and the
bank. Before, it set a ceiling from the measured headspeed, and reaching that
ceiling made the governor react about three times harder. Pitch tails, and the
DIRECT governor mode, are unchanged.

**The configuration resets when upgrading from a 4.7 development build.** The
new TTA settings change the stored PID profile and mixer layout
(`PG_PID_PROFILE` version 2, `PG_GENERIC_MIXER_CONFIG` version 1), so the first
boot resets the whole configuration to the defaults. Save a `diff all` before
flashing, then run `defaults` and paste it back. 4.6 configurations reset on
4.7 anyway.

**Check headspeed when using DIRECT governor mode with TTA.** In 4.6, with
`tta_gain` and `tta_limit` both set, the DIRECT mode output was twice the
throttle input, capped at `max_throttle` (#487). From 4.7 the output follows
the throttle input/curve again, plus only the TTA increment. Models tuned
on 4.6 will see a much lower throttle and headspeed than before: re-check the
throttle curve and headspeed before the first flight (#567).

## MSP Changes

- API version 12.10 (#484)

### MSP2_GET_SRXL2_ESC_CONFIG / MSP2_SET_SRXL2_ESC_CONFIG

- new, 0x5F16 / 0x5F17: the SRXL2 ESC settings (`pg/srxl2_esc.h`): payload version (U8, 1), `throttle_rate_hz` (U16), `telem_interval_frames` (U8), `motor2_channel` (U8, 0 = off, 2..32); the SET variant takes the same fields without the version byte. The throttle rate is applied through `motor_pwm_rate`, which the driver follows and adopts at runtime (capped at 250 Hz while the ESC is active), so GET returns the rate in effect; the other two are read at driver init and need a save and reboot (#537)

### MSP2_GET_AUX_CHANNEL_NAMES / MSP2_SET_AUX_CHANNEL_NAME

- new, 0x5F1A / 0x5F1B: the AUX channel names. GET returns the channel count (U8, 13), the name length (U8, 12), then 12 zero-padded ASCII bytes per channel. SET takes the channel (U8, 0 = AUX1) and up to 12 bytes of name; no bytes clears it. A longer name, a character outside printable ASCII, a `#` or a `?` is refused

### MSP_PID_PROFILE / MSP_SET_PID_PROFILE

- added `error_decay_gain_cyclic` (#457)

### MSP_MIXER_CONFIG / MSP_SET_MIXER_CONFIG

- added `tail_motor_lead` (U8, ms)

### MSP_GOVERNOR_PROFILE / MSP_SET_GOVERNOR_PROFILE

- added `gov_tta_threshold` (U8, ‰ tail throttle)
- added `gov_tta_bank_limit`, `gov_tta_bank_rate` (2 × U8, %)
- added `gov_tta_bank_release` (U8, % tail throttle)
- `gov_use_tta_banking` is bit 7 of `flags`

### MSP_MOTOR_CONFIG / MSP_ESC_SENSOR_CONFIG

- `SRXL2` inserted in the motor and ESC sensor protocol lists; `DISABLED` and `RECORD` values are shifted by one (#421)

### MSP2_GET_FBUS_SENSORS / MSP2_CLEAR_FBUS_SENSORS

- new commands (0x5F07, 0x5F08) to list and clear observed FBUS/S.Port sensors (#482)

### MSP2_GET_FBUS_MASTER_CONFIG / MSP2_SET_FBUS_MASTER_CONFIG

- new commands (0x5F09, 0x5F0A) to get/set forwarded sensors; applied without reboot (#482)

### MSP2_GET_TUNE_ADVISOR / MSP2_CLEAR_TUNE_ADVISOR

- new commands (0x5F10, 0x5F11): read one axis of the tune advisor statistics, or clear them (#523).
  Counted only while spooled up, airborne and in plain rate flight; RAM only. Two tunes are
  never mixed: editing the PID or rate profile flown (RC adjustment, MSP write) starts the statistics
  again, when arming or in flight. Switching to another profile keeps them: the reply describes the
  profile with more data from the last flight and the tune it was measured on, whichever profile is
  active by then. New commands only, the API version is unchanged.
- request `U8 axis` (0 roll, 1 pitch, 2 yaw); reply (51 bytes: one CRSF frame), payload v3:
  `U8 version, U8 flags` (bits 0-1 axis, bit 2 collecting, bits 3-5 rates_type), `U16 seconds`,
  `U32 P | F << 10 | B << 20, U8 iterm_relax_cutoff, U8 rc_rate, U8 s_rate`,
  `U16 ffCount, U8 ffGain x64, S8 ffCorr x100, U8 ffLagMs` (ffGain = gyro / setpoint at the best delay),
  3 x `U8 gain x64, U16 count` by request (40-100, 100-200, 200+ deg/s),
  3 x `U8 gain x64, U16 count` by |collective| (<25%, 25-50%, 50%+),
  `U16 fullCount, U16 fullSatCount, U8 fullRatio x100, U8 fullMaxRate` (10 deg/s steps),
  `U16 releases, U8 bigRebounds, U8 meanRebound x100, U8 meanOvershoot x64, U8 meanCounter x100,
S16 meanIterm x1000` (meanCounter is P+I+D+B, so tail and pitch precomp do not count),
  `U16 shakeCount, U8 shakeRms x4` (gyro RMS in deg/s, stick centred, high-passed at 2 Hz).
  Scaled values and bigRebounds saturate at their byte's range, counts at 65535. Payload v1 (67 bytes) and v2
  (71 bytes, adding the shake fields) were 16-bit throughout and were never released.
- request axis 3 for what the statistics were measured on; reply (9 bytes): `U8 version, U8 flags,
  U16 seconds` as above (axis bits 3), `U8 pid_profile, U8 rate_profile` (from 1), `U8 cyclic_polarity,
  U8 cyclic_ring, U8 iterm_relax_type`. Firmware without it answers with an error.

### MSP_SET_XACT_SCAN

New MSP command (161) to restart discovery of XACT servos on the F.Bus master link. No payload.
Returns an error if F.Bus master is not enabled or the system is armed (#518).

### MSP_XACT_SERVO_LIST

New MSP command (165) to list the XACT servos discovered since the last scan (#518).
Returns: U8 count, then per servo: U8 phyID, U8 appIdOffset, U8 conflict, U8 duplicateAppId, U8 ready, U8 channel.

### MSP_XACT_PARAMS

New MSP command (162) to read all parameters of one discovered XACT servo (#518). Payload: U8 phyID.
Starts a read if none has completed yet; repeat until `ready` is 1. `ready` stays 0 while any field
except the firmware version is unanswered, and the next request retries the read.
Returns: U8 ready, U8 conflict, U8 duplicateAppId, U8 physicalId, U8 appIdOffset, U8 firmwareVersion,
U16 dataRate, U8 range, U8 direction, U8 pulseType, U8 channel, S8 center, U8 holdingStrength,
U8 operationSmoothing, U8 deadband, U8 hasExtendedParams, U8 workingMode, U16 maxAngle.

### MSP_SET_XACT_PARAMS

New MSP command (163) to write the parameters of one discovered XACT servo (#518). Only changed fields are
written, followed by a save to the servo's flash. Payload: U8 targetPhyID, U8 physicalId, U8 appIdOffset,
U16 dataRate, U8 range, U8 direction, U8 pulseType, U8 channel, S8 center, U8 holdingStrength,
U8 operationSmoothing, U8 deadband, U8 workingMode, U16 maxAngle.
Returns an error if F.Bus master is not enabled, the system is armed, the servo is unknown, its
parameters have not been read yet, physicalId is above 26 or appIdOffset above 15, another servo
shares its App ID (unless the write changes it to an unused one), or earlier saves are still being sent. Succeeds without writing if no field
differs from the last read. No XACT traffic is sent while armed.

## CLI Changes

- added `srxl2esc_motor2_channel`: SRXL2 channel carrying motor 2 for dual-motor Smart ESCs, 0 = off, 2..32 (#537)
- added `airborne_mode`, `airborne_gyro_threshold`, `airborne_acc_threshold` (#480)
- added `horizon_angle_limit` (#479)
- added `error_decay_gain_cyclic` (#457)
- added `srxl2esc` command (#421)
- `SRXL2` added to `motor_pwm_protocol` and `esc_sensor_protocol` (#421)
- new serial function `FUNCTION_SRXL2_ESC` (2097152) (#421)

## Defaults

- `airborne_mode = CONSERVATIVE`, `airborne_gyro_threshold = 10`, `airborne_acc_threshold = 15` (#480)
- `horizon_angle_limit = 55` (#479)
- `error_decay_gain_cyclic = 0` (#457)
- Bus servo scale (`rneg`/`rpos`) changed from 1000 to 500, matching PWM servos; saved configs are unchanged (#515)

# 4.6.0

## Flight Performance

The decimator is changed to use a Bessel filter (#287). It should give more
consistent D-term reaction on transients.

PID Mode 4 is introduced for testing new features (#293). The current default
PID Mode 3 is maintained for backward compatibility.

## MSP Changes

### MSP_PID_PROFILE

- `error_rotation` parameter is unused (#294)

### MSP_SET_PID_PROFILE

- `error_rotation` parameter is unused (#294)

### MSP_PILOT_CONFIG

- added `modelFlags` parameter (#317)

### MSP_FLIGHT_STATS

- added `MSP_FLIGHT_STATS` and `MSP_SET_FLIGHT_STATS` (#317)

### MSP_SET_MOTOR_OVERRIDE

A 1.0s timeout is added to the override. The MSP call must be repeated
at least once per second to keep the override active (#304).

### MSP_SET_MOTOR

This legacy MSP call is disabled, as it does not have a timeout (#304).

### MSP_SET_4WIF_ESC_FWD_PROG

New MSP command (244) to select an ESC for forward programming over the 4-way interface. Payload: U8 ESC id; values in `0..MAX_SUPPORTED_MOTORS-1` select that ESC, while values `>= MAX_SUPPORTED_MOTORS` (for example `0xFF`) are treated as deselect/exit and return success. The only error conditions for command `244` are: the system is armed, the payload length is not exactly 1 byte, or the 4-way selection fails.

When a 4-way ESC is selected, `MSP_ESC_PARAMETERS` / `MSP_SET_ESC_PARAMETERS` now expose the detected target EEPROM payload for both AM32 and BLHeli_S SiLabs targets. AM32 continues to use the compact 48-byte payload; BLHeli_S uses the 0x70-byte BLHeli_S EEPROM layout and erases the containing settings page before writes.

### MSP_SET_PID_PROFILE

The `pid_mode` parameter can be now changed.

### MSP_GOVERNOR_PROFILE

Multiple changes (#314) (#353).

### MSP_GOVERNOR_CONFIG

Multiple changes (#314) (#353).

### MSP_BUS_SERVO_CONFIG

New MSP command (152) to retrieve BUS servo source configuration (18 channels).

### MSP_SET_BUS_SERVO_CONFIG

New MSP command (153) to configure individual BUS servo source settings. Payload: U8 index (0-17) + U8 sourceType (0=MIXER, 1=RX).

### MSP_GET_BUS_SERVO_CONFIG

New MSP command (157) to retrieve individual BUS servo source configuration. Payload: U8 index (0-17). Returns: U8 sourceType.

### MSP_SET_SERVO_CONFIG

New MSP command (124) to configure individual servo settings (PWM and BUS servos). Payload: U8 index + 8x U16 fields (mid, min, max, rneg, rpos, rate, speed, flags).

### MSP_GET_SERVO_CONFIG

New MSP command (125) to retrieve individual servo configuration. Payload: U8 index. Returns: 8x U16 fields (mid, min, max, rneg, rpos, rate, speed, flags).

### MSP_SET_SERVO_OVERRIDE_ALL

New MSP command (196) to set servo overrides for all servos in one call. Payload: U16 value (0=enable/center, 2001=disable).

### MSP_SET_SERVO_CENTER

New MSP command (213) to set just the servo center point. Payload: U8 index + U16 mid.

### MSP_GET_MIXER_INPUT

Add msp call to allow retrieving a single mixer line at a time (#361)

### MSP_GET_ADJUSTMENT_RANGE

Add msp call to allow retrieving a single adjustment line at a time (#362)

### MSP_SERVO

Modified to support bus servos:

- Condition: when bus servos are configured — e.g. the `SBUS_OUT` or `FBUS_MASTER` serial function is enabled.
- Returns: configured PWM servo outputs `S1–Sn` (up to `getServoCount()`), followed by all bus servo outputs `S9–S26` (starting at `BUS_SERVO_OFFSET`).
- Skipping behavior: any unconfigured PWM servos between `getServoCount()` and `BUS_SERVO_OFFSET` are skipped.

### MSP_SERVO_CONFIGURATIONS

Modified to support bus servos. When bus servos are configured:

- Mapping (indices → servo outputs):
  - indices `0` to `getServoCount()-1` → PWM servos `S1–S{getServoCount()}`
  - indices `getServoCount()` to `getServoCount()+17` → bus servos `S9–S26`

- Note: `getServoCount()` is used to determine how many PWM servos are present; any unconfigured PWM servos between `getServoCount()` and `BUS_SERVO_OFFSET` are skipped when assembling the returned list.

### MSP_SET_SERVO_CONFIGURATION

Modified to support bus servos. When bus servos are configured, the index parameter is mapped: indices 0 to (getServoCount()-1) map to PWM servos S1-Sn, indices getServoCount() to (getServoCount()+17) map to bus servos S9-S26.

### MSP_RC_TUNING

The `cyclic_ring` parameter is added (#345).

The `cyclic_polar` parameter is added (#426).

### MSP_GET_ADJUSTMENT_FUNCTION_IDS

Added a call to deliver the function id in use per slot (#398)

### MSP_BATTERY_STATE

The `batteryProfile` field is added. (#415)

### MSP_BATTERY_CONFIG

The `batteryCapacity` array is added. (#415)

The `batteryCellCount`, `vbatmincellvoltage`, `vbatmaxcellvoltage`,
`vbatfullcellvoltage` and `vbatwarningcellvoltage` arrays are added, one value
per battery profile. The legacy single-value fields report the active profile.

### MSP_SET_BATTERY_CONFIG

The `batteryCapacity` array is added. (#415)

The `batteryCellCount`, `vbatmincellvoltage`, `vbatmaxcellvoltage`,
`vbatfullcellvoltage` and `vbatwarningcellvoltage` arrays are added (optional).
The legacy single-value fields are stored into the active profile.

### MSP_BATTERY_PROFILE

New MSP command to get the active battery profile. (#415)

### MSP_SET_BATTERY_PROFILE

New MSP command to set the active battery profile. (#415)

### MSP_SETPOINT

New MSP command to get the current setpoint. (#443)

### MSP2_GET_SMARTFUEL_CONFIG

New Rotorflight MSPv2 command (`0x4000`) to get the SmartFuel configuration.

### MSP2_SET_SMARTFUEL_CONFIG

New Rotorflight MSPv2 command (`0x4001`) to set the SmartFuel configuration.

## CLI Changes

`pid_process_denom` is a divider for the PID loop speed vs. the gyro
output data rate (ODR). With #291 the output rate is halved, dropping
the PID loop rate to half too.

`error_rotation` parameter is removed in #294.

`model_set_name` parameter added (ON/OFF). Corresponds with bit 0 of `pilotConfig_t.modelFlags` and is used to indicate whether the Lua scripts should set the name of the model on the radio.

`model_tell_capacity` parameter added (ON/OFF). Corresponds with bit 1 of `pilotConfig_t.modelFlags` and is used to indicate whether the Lua scripts should announce the remaining capacity of the battery.

`board_name`, `board_design`, and `manufacturer_id` now display a detailed
incompatible-configuration warning and halt the system when an attempt is made
to change them after they have been set. Previously only an error was shown.

`deadband` parameter maximum value is changed from 32 to 100 (#327).

`rc_arm_throttle` parameter is removed (#332).

`rc_min_throttle` and `rc_max_throttle` parameters default to zero, indicating that
the actual values are calculated automatically (#332).

`gov_mode` now accepts values `OFF`, `LIMIT`, `DIRECT`, `ELECTRIC`, `NITRO`.

`gov_throttle_type` is added, with possible values `NORMAL`, `SWITCH`, `FUNCTION`.

`gov_spooldown_time` is added. Value in 1/10s increments.

`gov_idle_throttle` is added. Value in 0%..25%, with 0.1% steps.

`gov_auto_throttle` is added. Value in 0%..25%, with 0.1% steps.

`gov_bypass_throttle` is added. Value array of 9, with values in 0..200. Step is 0.5%.

`gov_use_<xyz>` flags have been added. Value is `OFF` or `ON`.

`gov_fallback_drop` is added. Value in 0..50%.

`gov_dyn_min_throttle` is added. Value in 0..100%.

`gov_collective_curve` is added. Value in 5..40.

`gov_autorotation_bailout_time` is removed.

`gov_autorotation_min_entry_time` is removed.

`gov_lost_headspeed_timeout` is removed.

`gov_spoolup_min_throttle` is removed.

`blackbox_log_governor` flag is added.

`bus_servo_source_type` parameter added. Array of 18 uint8 values where element `bus_servo_source_type[i]` selects the source type for BUS servo channel `i` (array indices 0–17 map to channel numbers 0–17). Value selects the source type: `MIXER` = 0, `RX` = 1. The "source index" is equal to the channel number — i.e. when `RX` is selected the RX input index equals the channel number, and when `MIXER` is selected the mixer channel index equals the channel number.

`fbus_master_frame_rate` parameter added. Value in 25..550 Hz, controls the FBUS Master output frame rate.

`fbus_master_pinswap` parameter added (ON/OFF). Swaps TX/RX pins on the FBUS Master serial port.

`fbus_master_inverted` parameter added (ON/OFF). Controls electrical inversion of the FBUS Master UART output.

`freq_input_minhz` parameter added. Value in 1..100 Hz, sets the minimum accepted frequency on the input sensor.

`rates_type` accepts `ROTORFLIGHT` (#345).

`cyclic_ring` meaning is changed. The value indicates % of the max rate.

`resource GYRO_CLK` added. Sets the pin for the gyro synchronisation clock, if supported.

`gyro_offset_yaw` is removed (#391).

`bat_capacity` parameter changed from a single value to an array of 6 values (one for each battery profile).

`bat_profile` parameter added. Value in 0-5, selects the active battery profile.

`battery_cell_count`, `vbat_max_cell_voltage`, `vbat_full_cell_voltage`,
`vbat_min_cell_voltage` and `vbat_warning_cell_voltage` changed from a single
value to an array of 6 values (one for each battery profile). This allows
profiles with different cell counts (e.g. 3S and 4S) and chemistries
(e.g. LiPo and LiHV). A single value in an old `diff` only sets profile 0.
Each profile must be ordered `min` <= `warning` <= `full` <= `max`; a profile
that is not ordered is reset to the defaults.

`pid_gyro_filter_type` and `yaw_precomp_filter_type` parameters are removed (#414).

`serialrx_provider` extended to include `IBUS2` as a protocol option

`smartfuel` parameter added (`OFF`/`VOLTAGE`/`CURRENT`/`COMBINED`). Selects the SmartFuel charge estimator mode.

`smartfuel_voltage_drop_rate` is in **millivolts per second** (mV/s): maximum downward slew of the internal filtered **per-cell** voltage used by the estimator. Range 0..250, default 10.

`smartfuel_charge_drop_rate` is in **0.01% units per second** (maximum drop rate of the displayed percentage once armed). Range 0..250, default 50.

`smartfuel_sag_gain` scales sag compensation from cyclic and collective stick load while airborne. Range 0..100, default 40.

## Defaults

`cbat_alert_percent` changed from 10 to 35 to better reflect heli usage.

`rescue_flip` default is changed from OFF to ON.

`deadband` and `yaw_deadband` defaults changed to 5.

`rc_min_throttle` and `rc_max_throttle` defaults are changed to 0.

`motor_poles` default is changed to 0,0,0,0.

`bus_servo_source_type` defaults to MIXER (0) for first 8 channels, RX (1) for channels 8-17.

`fbus_master_frame_rate` defaults to 500 Hz.

`fbus_master_pinswap` defaults to OFF (0).

`fbus_master_inverted` defaults to ON (SERIAL_INVERTED), which is the standard for FBUS receivers.

`rates_type` default is changed to `ROTORFLIGHT`.

`cyclic_ring` default is changed to 150%.

`rc_threshold` default for collective (4th element) is changed from 50 to 100 (5% to 10% stick) for airborne/hands-on detection.

`gyro_decimation_hz` default is changed to 500Hz (#405).

`blackbox_mode` default is changed to ARMED (#412).

`blackbox_log_governor` default is changed to ON (#412).

`blackbox_rolling_erase` default is changed to ON (#412).

`roll_srate` default is changed to 12 (#413).

`pitch_srate` default is changed to 12 (#413).

`yaw_srate` default is changed to 12 (#413).

`collective_srate` default is changed to 12 (#413).

`error_limit` default is changed to 45,45,60 (#425).

`offset_limit` default is changed to 90,90 (#425).

`stats_min_armed_time_s` default is changed to 15 (#460).

## CRSF Custom Telemetry

`BATTERY_PROFILE` sensor 0x1214 type U8 is added.

## Features

### Drop gyro ODR to 4k on F4 and F7 (#291)

The gyro output data rate is changed from 8k to 4k on F4 and F7.
This lowers the real-time load considerably, and gives more headroom for
other functions. It should not affect performance.

### Use Bessel filter in the decimator (#287)

Using a Bessel filter in decimator should give better phase response
near the cutoff frequency. This should give more consistent D-term
reaction to fast movements.

### Motor Override (#304)

A safety mechanism is added to the Motor Override that will turn off the throttle
if the override command is not repeated continuously. This guarantees that
the motor is not left running if the connection to the FC is interrupted.

### ELRS Custom Telemetry maximum frame size (#323)

The maximum size of custom telemetry frames is reduced to 32.
This will improve telemetry reception in poor radio conditions.

### ELRS RPM and Temperature telemetry frame types (#326)

The native ELRS telemetry can now send RPM and temperature data.
The RPM frame (0x0C) supports sending headspeed and tail speed.
The temperature frame (0x0D) supports MCU and ESC temperatures.

Two new RF Telemetry sensors are added: RPM (108) and TEMP (109).

### Throttle Range calculated automatically (#332)

The input throttle range is now calculated automatically from `rc_deflection`.
It can be still set by the user with `rc_min_throttle` and `rc_max_throttle`.
The parameter `rc_arm_throttle` is removed, and arming is allowed when
input throttle is well below `rc_min_throttle`.

### Motor Pole Count (#333)

The default pole count is now zero, which is effectively disabling the RPM input.
This forces the user to enter the correct number, before the RPM input can be used.

### PID Mode 4 (#293)

All new features and changes to the PID controller are done in the new PID mode 4.
The current PID Mode 3 will be kept as-is for backward compatibility.

**Changes:**

- axis_error changed from actual angle to I-term units
- I-gains, O-gains and F-gains forced to be the same for roll & pitch
- I-term decay forced if I-gain is zero (Rate Mode)
- Pitch B-gain scaled x10
- Roll B-gain and D-gain scaled /5
- Yaw precomp cutoff scaled by /10

### Governor Refactoring (#314) (#343) (#353)

The Governor has been refactored to accomodate I.C./nitro and other new features.

### Rotorflight Rates (#345)

A new Rates systems is added for helicopter applications. `ROTORFLIGHT` rates is
controlled by three parameters: maximum rate, expo, and shape.

### Gyro calibration (#391)

The previous gyro calibration (sum/variance and sample counting) is replaced
with a filter-based flow: raw data is passed through a Bessel noise filter,
then split into DC (bias) and high-frequency components via PT filters.
When the minimum sample count (from `gyro_calib_duration`) is reached and
the smoothed high-frequency envelope is below `gyro_calib_noise_limit` on
all axes, the DC estimate is stored as the gyro zero and calibration
completes. The existing CLI parameters are unchanged.

### RPM Filter Presets (#406)

Minor changes introduced to all three presets for better match to common
use cases.

### Servo/Mixer Override disables arming (#431)

A new arming disabled flag `OVERRIDE` was added. It is activated if either
servo or mixer override is active.

### SmartFuel Battery Charge Estimator (#463)

A new battery charge estimator is added that provides a monotonically
non-increasing remaining-charge percentage suitable for telemetry, audible
warnings, and Lua scripts.

The estimator runs at the voltage task rate and combines:

- a slew-rate-limited per-cell voltage (`smartfuel_voltage_drop_rate`),
- a stick-load voltage-sag compensation while airborne, scaled by
  `smartfuel_sag_gain` (cyclic + collective deflection),
- a sigmoid voltage-to-charge curve clamped between `vbat_min_cell` and
  `vbat_full_cell`,
- optional coulomb counting from the measured current and the active
  `bat_capacity` profile,
- a slew-rate limit on the displayed charge level while armed
  (`smartfuel_charge_drop_rate`), so the reported percentage cannot
  bounce back up during flight.

The mode is selected by the `smartfuel` parameter (`OFF` / `VOLTAGE` /
`CURRENT` / `COMBINED`). When enabled, `getBatteryChargeLevel()` returns
the SmartFuel estimate instead of the legacy capacity-based percentage,
and the value is always reported as available regardless of whether
`bat_capacity` is configured.

## Receiver Protocols

### IBUS 2 Support (#424)

Support for the IBUS2 protocol for control link and basic telemetry using the ibus hub protocol.

## Bug Fixes

### S.PORT telemetry Scaling for attitude sensors

The attitiude sensors where found to be out by a factor of 10. The scaling
in the firmware has been adjusted to set these correctly. (#313)
