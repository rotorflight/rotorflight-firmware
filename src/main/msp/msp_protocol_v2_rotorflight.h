/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#define MSP2_GET_SMARTFUEL_CONFIG           0x4000
#define MSP2_SET_SMARTFUEL_CONFIG           0x4001

#define MSP2_GET_FBUS_SENSORS               0x5F07
#define MSP2_CLEAR_FBUS_SENSORS             0x5F08
#define MSP2_GET_FBUS_MASTER_CONFIG         0x5F09
#define MSP2_SET_FBUS_MASTER_CONFIG         0x5F0A

#define MSP2_GET_CRSF_SENSORS_STATUS        0x5F0B

// action: 0 = poll only, 1 = (re)start a scan, 2 = stop - cycles ESC
// telemetry halfDuplex/pinSwap live for the already-configured protocol and
// reports which combo (if any) produces a valid frame.
#define MSP2_ESC_SENSOR_TRIAL               0x5F0C

// In-flight rate-loop statistics (flight/tune_advisor.c) and their reset. 0x5F10, not 0x5F0C:
// 0x5F0C/0x5F0D are claimed by open PRs (#490, #500).
#define MSP2_GET_TUNE_ADVISOR               0x5F10
#define MSP2_CLEAR_TUNE_ADVISOR             0x5F11

// action: 0 = poll only, 1 = (re)start a scan, 2 = stop/cancel - cycles
// serialrx_inverted/halfDuplex/pinSwap live for the already-configured
// serialrx_provider and reports which combo (if any) produces signal.
#define MSP2_RX_SERIAL_TRIAL                0x5F12

// action: 0 = poll only, 1 = (re)start - detects the right-angle board
// alignment from a level baseline followed by a tail lift, and applies it
// (unsaved) on success.
#define MSP2_BOARD_AUTO_ALIGN               0x5F13

// action: 0 = read only, 1 = tail pin to SERVO 4, 2 = tail pin to MOTOR 2.
// Replies with where the tail pin is (tailOutput_e) and the result of the
// action (tailOutputResult_e). Changes the config unsaved; it takes effect
// after a save and reboot. Actions 1 and 2 are refused while armed.
#define MSP2_TAIL_MOTOR_OUTPUT              0x5F14

// Latest decoded FBUS/S.Port sensor values (drivers/fbus_sensor.c), one block per
// sensor type, for the configurator's sensors tab. 0x5F15, not 0x5F14: that one is
// claimed by an open PR (#541).
#define MSP2_GET_FBUS_SENSORS_STATUS        0x5F15

// SRXL2 ESC bus settings (pg/srxl2_esc.h): throttle rate, telemetry poll interval
// and the channel carrying motor 2 (0 = single motor). CLI srxl2esc_* settings.
#define MSP2_GET_SRXL2_ESC_CONFIG           0x5F16
#define MSP2_SET_SRXL2_ESC_CONFIG           0x5F17

// AUX channel names (pg/aux_name.h), labels only. 0x5F18-0x5F19 are claimed by an open PR (#642).
// GET reply: U8 channel count, U8 name length N, then N zero-padded bytes per channel.
// SET request: U8 channel (0 = AUX1), then up to N bytes of name (none clears it).
#define MSP2_GET_AUX_CHANNEL_NAMES          0x5F1A
#define MSP2_SET_AUX_CHANNEL_NAME           0x5F1B

