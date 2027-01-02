/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <limits.h>
#include <ctype.h>

#include "platform.h"

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"

#include "build/build_config.h"
#include "build/debug.h"
#include "build/version.h"

#include "cli/cli.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/color.h"
#include "common/huffman.h"
#include "common/maths.h"
#include "common/printf.h"
#include "common/streambuf.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/config_eeprom.h"
#include "config/feature.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/bus_i2c.h"
#include "drivers/bus_spi.h"
#include "drivers/camera_control.h"
#include "drivers/compass/compass.h"
#include "drivers/display.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/fbus_sensor.h"
#include "drivers/crsf_sensors.h"
#include "drivers/fbus_xact.h"
#include "drivers/flash.h"
#include "drivers/io.h"
#include "drivers/motor.h"
#include "drivers/osd.h"
#include "drivers/pwm_output.h"
#include "drivers/sdcard.h"
#include "drivers/serial.h"
#include "drivers/serial_escserial.h"
#include "drivers/system.h"
#include "drivers/usb_msc.h"
#include "drivers/vtx_common.h"
#include "drivers/vtx_table.h"
#include "drivers/freq.h"

#include "fc/board_info.h"
#include "fc/rc_rates.h"
#include "fc/core.h"
#include "fc/dispatch.h"
#include "fc/rc.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/rescue.h"
#include "flight/gps_rescue.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/position.h"
#include "flight/rpm_filter.h"
#include "flight/servos.h"
#include "flight/tune_advisor.h"
#include "flight/governor.h"

#include "io/asyncfatfs/asyncfatfs.h"
#include "io/beeper.h"
#include "io/flashfs.h"
#include "io/gps.h"
#include "io/ledstrip.h"
#include "io/serial.h"
#include "io/serial_4way.h"
#include "io/servos.h"
#include "io/usb_msc.h"
#include "io/vtx_control.h"
#include "io/vtx.h"

#include "msp/msp_box.h"
#include "msp/msp_protocol.h"
#include "msp/msp_protocol_v2_betaflight.h"
#include "msp/msp_protocol_v2_rotorflight.h"
#include "msp/msp_protocol_v2_common.h"
#include "msp/msp_serial.h"

#include "osd/osd.h"
#include "osd/osd_elements.h"
#include "osd/osd_warnings.h"

#include "pg/beeper.h"
#include "pg/board.h"
#include "pg/dyn_notch.h"
#include "pg/gyrodev.h"
#include "pg/motor.h"
#include "pg/rx.h"
#include "pg/rx_spi.h"
#include "pg/stats.h"
#include "pg/usb.h"
#include "pg/vcd.h"
#include "pg/vtx_table.h"
#include "pg/battery.h"
#include "pg/sbus_output.h"
#include "pg/fbus_master.h"
#include "pg/bus_servo.h"
#include "pg/aux_name.h"
#ifdef USE_SRXL2_ESC
#include "pg/srxl2_esc.h"
#endif

#include "rx/rx.h"
#include "rx/rx_bind.h"
#include "rx/msp.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/smartfuel.h"
#include "sensors/boardalignment.h"
#include "sensors/boardalignment_auto.h"
#include "sensors/compass.h"
#include "sensors/esc_sensor.h"
#include "sensors/gyro.h"
#include "sensors/gyro_init.h"
#include "sensors/rangefinder.h"

#include "telemetry/msp_shared.h"
#include "telemetry/telemetry.h"

#ifdef USE_HARDWARE_REVISION_DETECTION
#include "hardware_revision.h"
#endif

#include "msp.h"


static const char * const flightControllerIdentifier = FC_FIRMWARE_IDENTIFIER; // 4 UPPER CASE alpha numeric characters that identify the flight controller.

enum {
    MSP_REBOOT_FIRMWARE = 0,
    MSP_REBOOT_BOOTLOADER_ROM,
    MSP_REBOOT_MSC,
    MSP_REBOOT_MSC_UTC,
    MSP_REBOOT_BOOTLOADER_FLASH,
    MSP_REBOOT_COUNT,
};

static uint8_t rebootMode;

typedef enum {
    MSP_SDCARD_STATE_NOT_PRESENT = 0,
    MSP_SDCARD_STATE_FATAL       = 1,
    MSP_SDCARD_STATE_CARD_INIT   = 2,
    MSP_SDCARD_STATE_FS_INIT     = 3,
    MSP_SDCARD_STATE_READY       = 4
} mspSDCardState_e;

typedef enum {
    MSP_SDCARD_FLAG_SUPPORTED   = 1
} mspSDCardFlags_e;

typedef enum {
    MSP_FLASHFS_FLAG_READY       = 1,
    MSP_FLASHFS_FLAG_SUPPORTED  = 2
} mspFlashFsFlags_e;

typedef enum {
    MSP_PASSTHROUGH_ESC_SIMONK = PROTOCOL_SIMONK,
    MSP_PASSTHROUGH_ESC_BLHELI = PROTOCOL_BLHELI,
    MSP_PASSTHROUGH_ESC_KISS = PROTOCOL_KISS,
    MSP_PASSTHROUGH_ESC_KISSALL = PROTOCOL_KISSALL,
    MSP_PASSTHROUGH_ESC_CASTLE = PROTOCOL_CASTLE,

    MSP_PASSTHROUGH_SERIAL_ID = 0xFD,
    MSP_PASSTHROUGH_SERIAL_FUNCTION_ID = 0xFE,

    MSP_PASSTHROUGH_ESC_4WAY = 0xFF,
} mspPassthroughType_e;

#define RATEPROFILE_MASK (1 << 7)

#define RTC_NOT_SUPPORTED 0xff

typedef enum {
    DEFAULTS_TYPE_BASE = 0,
    DEFAULTS_TYPE_CUSTOM,
} defaultsType_e;

#ifdef USE_VTX_TABLE
static bool vtxTableNeedsInit = false;
#endif

static int mspDescriptor = 0;

mspDescriptor_t mspDescriptorAlloc(void)
{
    return (mspDescriptor_t)mspDescriptor++;
}

static uint32_t mspArmingDisableFlags = 0;

static void mspArmingDisableByDescriptor(mspDescriptor_t desc)
{
    mspArmingDisableFlags |= (1 << desc);
}

static void mspArmingEnableByDescriptor(mspDescriptor_t desc)
{
    mspArmingDisableFlags &= ~(1 << desc);
}

static bool mspIsMspArmingEnabled(void)
{
    return mspArmingDisableFlags == 0;
}

#define MSP_PASSTHROUGH_ESC_4WAY 0xff

static uint8_t mspPassthroughMode;
static uint8_t mspPassthroughArgument;

#ifdef USE_ESCSERIAL
static void mspEscPassthroughFn(serialPort_t *serialPort)
{
    escEnablePassthrough(serialPort, &motorConfig()->dev, mspPassthroughArgument, mspPassthroughMode);
}
#endif

static serialPort_t *mspFindPassthroughSerialPort(void)
{
    serialPortUsage_t *portUsage = NULL;

    switch (mspPassthroughMode) {
    case MSP_PASSTHROUGH_SERIAL_ID:
    {
        portUsage = findSerialPortUsageByIdentifier(mspPassthroughArgument);
        break;
    }
    case MSP_PASSTHROUGH_SERIAL_FUNCTION_ID:
    {
        const serialPortConfig_t *portConfig = findSerialPortConfig(1 << mspPassthroughArgument);
        if (portConfig) {
            portUsage = findSerialPortUsageByIdentifier(portConfig->identifier);
        }
        break;
    }
    }
    return portUsage ? portUsage->serialPort : NULL;
}

static void mspSerialPassthroughFn(serialPort_t *serialPort)
{
    serialPort_t *passthroughPort = mspFindPassthroughSerialPort();
    if (passthroughPort && serialPort) {
        serialPassthrough(passthroughPort, serialPort, NULL, NULL);
    }
}

static void mspFcSetPassthroughCommand(sbuf_t *dst, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn)
{
    const unsigned int dataSize = sbufBytesRemaining(src);
    if (dataSize == 0) {
        // Legacy format
        mspPassthroughMode = MSP_PASSTHROUGH_ESC_4WAY;
    } else {
        mspPassthroughMode = sbufReadU8(src);
        mspPassthroughArgument = sbufReadU8(src);
    }

    switch (mspPassthroughMode) {
    case MSP_PASSTHROUGH_SERIAL_ID:
    case MSP_PASSTHROUGH_SERIAL_FUNCTION_ID:
        if (mspFindPassthroughSerialPort()) {
            if (mspPostProcessFn) {
                *mspPostProcessFn = mspSerialPassthroughFn;
            }
            sbufWriteU8(dst, 1);
        } else {
            sbufWriteU8(dst, 0);
        }
        break;
#ifdef USE_SERIAL_4WAY_BLHELI_INTERFACE
    case MSP_PASSTHROUGH_ESC_4WAY:
        // get channel number
        // switch all motor lines HI
        // reply with the count of ESC found
        sbufWriteU8(dst, esc4wayInit());

        if (mspPostProcessFn) {
            *mspPostProcessFn = esc4wayProcess;
        }
        break;

#ifdef USE_ESCSERIAL
    case MSP_PASSTHROUGH_ESC_SIMONK:
    case MSP_PASSTHROUGH_ESC_BLHELI:
    case MSP_PASSTHROUGH_ESC_KISS:
    case MSP_PASSTHROUGH_ESC_KISSALL:
    case MSP_PASSTHROUGH_ESC_CASTLE:
        if (mspPassthroughArgument < getMotorCount() || (mspPassthroughMode == MSP_PASSTHROUGH_ESC_KISS && mspPassthroughArgument == ALL_MOTORS)) {
            sbufWriteU8(dst, 1);

            if (mspPostProcessFn) {
                *mspPostProcessFn = mspEscPassthroughFn;
            }

            break;
        }
        FALLTHROUGH;
#endif // USE_ESCSERIAL
#endif //USE_SERIAL_4WAY_BLHELI_INTERFACE
    default:
        sbufWriteU8(dst, 0);
    }
}

// TODO: Remove the pragma once this is called from unconditional code
#pragma GCC diagnostic ignored "-Wunused-function"
static void configRebootUpdateCheckU8(uint8_t *parm, uint8_t value)
{
    if (*parm != value) {
        setRebootRequired();
    }
    *parm = value;
}
#pragma GCC diagnostic pop

static void mspRebootFn(serialPort_t *serialPort)
{
    UNUSED(serialPort);

    // Last check before the reset, whichever path the request came on
    if (ARMING_FLAG(ARMED)) {
        return;
    }

    switch (rebootMode) {
    case MSP_REBOOT_FIRMWARE:
        systemReset(RESET_NONE);
        break;

    case MSP_REBOOT_BOOTLOADER_ROM:
        systemReset(RESET_BOOTLOADER_REQUEST_ROM);
        break;

#if defined(USE_USB_MSC)
    case MSP_REBOOT_MSC:
    case MSP_REBOOT_MSC_UTC: {
#ifdef USE_RTC_TIME
        const int16_t timezoneOffsetMinutes = (rebootMode == MSP_REBOOT_MSC) ? timeConfig()->tz_offsetMinutes : 0;
        systemResetToMsc(timezoneOffsetMinutes);
#else
        systemResetToMsc(0);
#endif
        }
        break;
#endif

#if defined(USE_FLASH_BOOT_LOADER)
    case MSP_REBOOT_BOOTLOADER_FLASH:
        systemReset(RESET_BOOTLOADER_REQUEST_FLASH);
        break;
#endif

    default:
        return;
    }

    // control should never return here.
    while (true) ;
}

#define MSP_DISPATCH_DELAY_US 1000000

void mspReboot(dispatchEntry_t* self)
{
    UNUSED(self);

    mspRebootFn(NULL);
}

dispatchEntry_t mspRebootEntry =
{
    mspReboot, 0, NULL, false
};

void writeReadEeprom(dispatchEntry_t* self)
{
    UNUSED(self);

    if (ARMING_FLAG(ARMED)) {
        return;
    }

    writeEEPROM();
    readEEPROM();

#ifdef USE_VTX_TABLE
    if (vtxTableNeedsInit) {
        vtxTableNeedsInit = false;
        vtxTableInit();  // Reinitialize and refresh the in-memory copies
    }
#endif
}

dispatchEntry_t writeReadEepromEntry =
{
    writeReadEeprom, 0, NULL, false
};

static void serializeSDCardSummaryReply(sbuf_t *dst)
{
    uint8_t flags = 0;
    uint8_t state = 0;
    uint8_t lastError = 0;
    uint32_t freeSpace = 0;
    uint32_t totalSpace = 0;

#if defined(USE_SDCARD)
    if (sdcardConfig()->mode != SDCARD_MODE_NONE) {
        flags = MSP_SDCARD_FLAG_SUPPORTED;

        // Merge the card and filesystem states together
        if (!sdcard_isInserted()) {
            state = MSP_SDCARD_STATE_NOT_PRESENT;
        } else if (!sdcard_isFunctional()) {
            state = MSP_SDCARD_STATE_FATAL;
        } else {
            switch (afatfs_getFilesystemState()) {
            case AFATFS_FILESYSTEM_STATE_READY:
                state = MSP_SDCARD_STATE_READY;
                break;

            case AFATFS_FILESYSTEM_STATE_INITIALIZATION:
             if (sdcard_isInitialized()) {
                 state = MSP_SDCARD_STATE_FS_INIT;
             } else {
                 state = MSP_SDCARD_STATE_CARD_INIT;
             }
             break;

            case AFATFS_FILESYSTEM_STATE_FATAL:
            case AFATFS_FILESYSTEM_STATE_UNKNOWN:
            default:
                state = MSP_SDCARD_STATE_FATAL;
                break;
            }
        }

        lastError = afatfs_getLastError();
        // Write free space and total space in kilobytes
        if (state == MSP_SDCARD_STATE_READY) {
            freeSpace = afatfs_getContiguousFreeSpace() / 1024;
            totalSpace = sdcard_getMetadata()->numBlocks / 2;
        }
    }
#endif

    sbufWriteU8(dst, flags);
    sbufWriteU8(dst, state);
    sbufWriteU8(dst, lastError);
    sbufWriteU32(dst, freeSpace);
    sbufWriteU32(dst, totalSpace);
}

static void serializeDataflashSummaryReply(sbuf_t *dst)
{
#ifdef USE_FLASHFS
    if (flashfsIsSupported()) {
        uint8_t flags = MSP_FLASHFS_FLAG_SUPPORTED;
        flags |= (flashfsIsReady() ? MSP_FLASHFS_FLAG_READY : 0);

        const flashPartition_t *flashPartition = flashPartitionFindByType(FLASH_PARTITION_TYPE_FLASHFS);

        sbufWriteU8(dst, flags);
        sbufWriteU32(dst, FLASH_PARTITION_SECTOR_COUNT(flashPartition));
        sbufWriteU32(dst, flashfsGetSize());
        sbufWriteU32(dst, flashfsGetOffset()); // Effectively the current number of bytes stored on the volume
    } else
#endif

    // FlashFS is not configured or valid device is not detected
    {
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU32(dst, 0);
    }
}

#ifdef USE_FLASHFS
enum compressionType_e {
    NO_COMPRESSION,
    HUFFMAN
};

static void serializeDataflashReadReply(sbuf_t *dst, uint32_t address, const uint16_t size, bool useLegacyFormat, bool allowCompression)
{
    STATIC_ASSERT(MSP_PORT_DATAFLASH_INFO_SIZE >= 16, MSP_PORT_DATAFLASH_INFO_SIZE_invalid);

    uint16_t readLen = size;
    const int bytesRemainingInBuf = sbufBytesRemaining(dst) - MSP_PORT_DATAFLASH_INFO_SIZE;
    if (readLen > bytesRemainingInBuf) {
        readLen = bytesRemainingInBuf;
    }
    // size will be lower than that requested if we reach end of volume
    const uint32_t flashfsSize = flashfsGetSize();
    if (readLen > flashfsSize - address) {
        // truncate the request
        readLen = flashfsSize - address;
    }
    sbufWriteU32(dst, address);

    // legacy format does not support compression
#ifdef USE_HUFFMAN
    const uint8_t compressionMethod = (!allowCompression || useLegacyFormat) ? NO_COMPRESSION : HUFFMAN;
#else
    const uint8_t compressionMethod = NO_COMPRESSION;
    UNUSED(allowCompression);
#endif

    if (compressionMethod == NO_COMPRESSION) {

        uint16_t *readLenPtr = (uint16_t *)sbufPtr(dst);
        if (!useLegacyFormat) {
            // new format supports variable read lengths
            sbufWriteU16(dst, readLen);
            sbufWriteU8(dst, 0); // placeholder for compression format
        }

        const int bytesRead = flashfsReadAbs(address, sbufPtr(dst), readLen);

        if (!useLegacyFormat) {
            // update the 'read length' with the actual amount read from flash.
            *readLenPtr = bytesRead;
        }

        sbufAdvance(dst, bytesRead);

        if (useLegacyFormat) {
            // pad the buffer with zeros
            for (int i = bytesRead; i < size; i++) {
                sbufWriteU8(dst, 0);
            }
        }
    } else {
#ifdef USE_HUFFMAN
        // compress in 256-byte chunks
        const uint16_t READ_BUFFER_SIZE = 256;
        // This may be DMAable, so make it cache aligned
        __attribute__ ((aligned(32))) uint8_t readBuffer[READ_BUFFER_SIZE];

        huffmanState_t state = {
            .bytesWritten = 0,
            .outByte = sbufPtr(dst) + sizeof(uint16_t) + sizeof(uint8_t) + HUFFMAN_INFO_SIZE,
            .outBufLen = readLen,
            .outBit = 0x80,
        };
        *state.outByte = 0;

        uint16_t bytesReadTotal = 0;
        // read until output buffer overflows or flash is exhausted
        while (state.bytesWritten < state.outBufLen && address + bytesReadTotal < flashfsSize) {
            const int bytesRead = flashfsReadAbs(address + bytesReadTotal, readBuffer,
                MIN(sizeof(readBuffer), flashfsSize - address - bytesReadTotal));

            const int status = huffmanEncodeBufStreaming(&state, readBuffer, bytesRead, huffmanTable);
            if (status == -1) {
                // overflow
                break;
            }

            bytesReadTotal += bytesRead;
        }

        if (state.outBit != 0x80) {
            ++state.bytesWritten;
        }

        // header
        sbufWriteU16(dst, HUFFMAN_INFO_SIZE + state.bytesWritten);
        sbufWriteU8(dst, compressionMethod);
        // payload
        sbufWriteU16(dst, bytesReadTotal);
        sbufAdvance(dst, state.bytesWritten);
#endif
    }
}
#endif // USE_FLASHFS

/*
 * Returns true if the command was processd, false otherwise.
 * May set mspPostProcessFunc to a function to be called once the command has been processed
 */
static bool mspCommonProcessOutCommand(int16_t cmdMSP, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn)
{
    UNUSED(mspPostProcessFn);

    switch (cmdMSP) {
    case MSP_API_VERSION:
        sbufWriteU8(dst, MSP_PROTOCOL_VERSION);
        sbufWriteU8(dst, API_VERSION_MAJOR);
        sbufWriteU8(dst, API_VERSION_MINOR);
        break;

    case MSP_FC_VARIANT:
        sbufWriteData(dst, flightControllerIdentifier, FLIGHT_CONTROLLER_IDENTIFIER_LENGTH);
        break;

    case MSP_FC_VERSION:
        sbufWriteU8(dst, FC_VERSION_MAJOR);
        sbufWriteU8(dst, FC_VERSION_MINOR);
        sbufWriteU8(dst, FC_VERSION_PATCH_LEVEL);
        break;

    case MSP_BOARD_INFO:
    {
        sbufWriteData(dst, systemConfig()->boardIdentifier, BOARD_IDENTIFIER_LENGTH);
#ifdef USE_HARDWARE_REVISION_DETECTION
        sbufWriteU16(dst, hardwareRevision);
#else
        sbufWriteU16(dst, 0); // No other build targets currently have hardware revision detection.
#endif
#if defined(USE_MAX7456)
        sbufWriteU8(dst, 2);  // 2 == FC with MAX7456
#else
        sbufWriteU8(dst, 0);  // 0 == FC
#endif

        // Target capabilities (uint8)
#define TARGET_HAS_VCP 0
#define TARGET_HAS_SOFTSERIAL 1
#define TARGET_IS_UNIFIED 2
#define TARGET_HAS_FLASH_BOOTLOADER 3
#define TARGET_SUPPORTS_CUSTOM_DEFAULTS 4
#define TARGET_HAS_CUSTOM_DEFAULTS 5
#define TARGET_SUPPORTS_RX_BIND 6

        uint8_t targetCapabilities = 0;
#ifdef USE_VCP
        targetCapabilities |= BIT(TARGET_HAS_VCP);
#endif
#if defined(USE_SOFTSERIAL1) || defined(USE_SOFTSERIAL2)
        targetCapabilities |= BIT(TARGET_HAS_SOFTSERIAL);
#endif
#if defined(USE_UNIFIED_TARGET)
        targetCapabilities |= BIT(TARGET_IS_UNIFIED);
#endif
#if defined(USE_FLASH_BOOT_LOADER)
        targetCapabilities |= BIT(TARGET_HAS_FLASH_BOOTLOADER);
#endif
#if defined(USE_CUSTOM_DEFAULTS)
        targetCapabilities |= BIT(TARGET_SUPPORTS_CUSTOM_DEFAULTS);
        if (hasCustomDefaults()) {
            targetCapabilities |= BIT(TARGET_HAS_CUSTOM_DEFAULTS);
        }
#endif
#if defined(USE_RX_BIND)
        if (getRxBindSupported()) {
            targetCapabilities |= BIT(TARGET_SUPPORTS_RX_BIND);
        }
#endif

        sbufWriteU8(dst, targetCapabilities);

        // Target name with explicit length
        sbufWriteU8(dst, strlen(targetName));
        sbufWriteData(dst, targetName, strlen(targetName));

#if defined(USE_BOARD_INFO)
        // Board name with explicit length
        char *value = getBoardName();
        sbufWriteU8(dst, strlen(value));
        sbufWriteString(dst, value);

        // Board design with explicit length
        value = getBoardDesign();
        sbufWriteU8(dst, strlen(value));
        sbufWriteString(dst, value);

        // Manufacturer id with explicit length
        value = getManufacturerId();
        sbufWriteU8(dst, strlen(value));
        sbufWriteString(dst, value);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif

#if defined(USE_SIGNATURE)
        // Signature
        sbufWriteData(dst, getSignature(), SIGNATURE_LENGTH);
#else
        uint8_t emptySignature[SIGNATURE_LENGTH];
        memset(emptySignature, 0, sizeof(emptySignature));
        sbufWriteData(dst, &emptySignature, sizeof(emptySignature));
#endif

        sbufWriteU8(dst, getMcuTypeId());

        // Added in API version 1.42
        sbufWriteU8(dst, systemConfig()->configurationState);

        // Added in API version 1.43
        sbufWriteU16(dst, gyro.sampleRateHz); // informational so the configurator can display the correct gyro/pid frequencies in the drop-down

        // Configuration warnings / problems (uint32_t)
#define PROBLEM_ACC_NEEDS_CALIBRATION 0
#define PROBLEM_MOTOR_PROTOCOL_DISABLED 1

        uint32_t configurationProblems = 0;

#if defined(USE_ACC)
        if (sensors(SENSOR_ACC) && !accHasBeenCalibrated()) {
            configurationProblems |= BIT(PROBLEM_ACC_NEEDS_CALIBRATION);
        }
#endif

        if (!checkMotorProtocolEnabled(&motorConfig()->dev)) {
            configurationProblems |= BIT(PROBLEM_MOTOR_PROTOCOL_DISABLED);
        }

        sbufWriteU32(dst, configurationProblems);

        // Added in MSP API 1.44
#if defined(USE_SPI)
        sbufWriteU8(dst, spiGetRegisteredDeviceCount());
#else
        sbufWriteU8(dst, 0);
#endif
#if defined(USE_I2C)
        sbufWriteU8(dst, i2cGetRegisteredDeviceCount());
#else
        sbufWriteU8(dst, 0);
#endif

        break;
    }

    case MSP_BUILD_INFO:
        sbufWriteData(dst, buildDate, BUILD_DATE_LENGTH);
        sbufWriteData(dst, buildTime, BUILD_TIME_LENGTH);
        sbufWriteData(dst, shortGitRevision, GIT_SHORT_REVISION_LENGTH);
        const char *version = FC_VERSION_STRING;
        sbufWriteU8(dst, strlen(version));
        sbufWriteString(dst, version);
        break;

    case MSP_ANALOG:
        sbufWriteU8(dst, (uint8_t)constrain(getLegacyBatteryVoltage(), 0, UINT8_MAX));
        sbufWriteU16(dst, (uint16_t)constrain(getBatteryCapacityUsed(), 0, UINT16_MAX));
        sbufWriteU16(dst, getRssi());
        sbufWriteU16(dst, (uint16_t)constrain(getBatteryCurrent(), 0, UINT16_MAX));
        sbufWriteU16(dst, (uint16_t)constrain(getBatteryVoltage(), 0, UINT16_MAX));
        break;

    case MSP_DEBUG:
        for (int i = 0; i < DEBUG_VALUE_COUNT; i++) {
            sbufWriteU32(dst, debug[i]);
        }
        break;

    case MSP_UID:
        sbufWriteU32(dst, U_ID_0);
        sbufWriteU32(dst, U_ID_1);
        sbufWriteU32(dst, U_ID_2);
        break;

    case MSP_FEATURE_CONFIG:
        sbufWriteU32(dst, featureConfig()->enabledFeatures);
        break;

#ifdef USE_BEEPER
    case MSP_BEEPER_CONFIG:
        sbufWriteU32(dst, beeperConfig()->beeper_off_flags);
        sbufWriteU8(dst, beeperConfig()->dshotBeaconTone);
        sbufWriteU32(dst, beeperConfig()->dshotBeaconOffFlags);
        break;
#endif

#ifdef USE_ESC_SENSOR
    case MSP_ESC_SENSOR_CONFIG:
        sbufWriteU8(dst, escSensorConfig()->protocol);
        sbufWriteU8(dst, escSensorConfig()->halfDuplex);
        sbufWriteU16(dst, escSensorConfig()->update_hz);
        sbufWriteU16(dst, escSensorConfig()->current_offset);
        sbufWriteU32(dst, 0); // Was HW4 parameters
        sbufWriteU8(dst, escSensorConfig()->pinSwap);
        sbufWriteS8(dst, escSensorConfig()->voltage_correction);
        sbufWriteS8(dst, escSensorConfig()->current_correction);
        sbufWriteS8(dst, escSensorConfig()->consumption_correction);
        break;

    case MSP_ESC_PARAMETERS:
        {
            const uint8_t len = escGetParamBufferLength();
            if (len == 0)
                return false;

            sbufWriteData(dst, escGetParamBuffer(), len);
        }
        break;
#endif

    case MSP_BATTERY_STATE:
        sbufWriteU8(dst, getBatteryState());
        sbufWriteU8(dst, getBatteryCellCount());
        sbufWriteU16(dst, getBatteryCapacity());  // mAh
        sbufWriteU16(dst, constrain(getBatteryCapacityUsed(), 0, UINT16_MAX));      // mAh
        sbufWriteU16(dst, getBatteryVoltage());                                     // 10mV steps
        sbufWriteU16(dst, constrain(getBatteryCurrent(), 0, UINT16_MAX));           // 10mA steps
        sbufWriteU8(dst, getBatteryChargeLevel());                                  // %
        sbufWriteU8(dst, batteryConfig()->batteryProfile); // The battery profile
        break;

    case MSP_VOLTAGE_METERS:
        // write out id and voltage meter values, once for each meter we support
        for (int i = 0; i < voltageMeterCount; i++) {
            uint8_t id = voltageMeterIds[i];
            voltageMeter_t meter;
            if (voltageMeterRead(id, &meter)) {
                sbufWriteU8(dst, id);
                sbufWriteU16(dst, constrain(meter.voltage, 0, UINT16_MAX));  // mV
            }
        }
        break;

    case MSP_CURRENT_METERS: {
        // write out id and current meter values, once for each meter we support
        for (int i = 0; i < currentMeterCount; i++) {
            uint8_t id = currentMeterIds[i];
            currentMeter_t meter;
            if (currentMeterRead(id, &meter)) {
                sbufWriteU8(dst, id);
                sbufWriteU16(dst, constrain(meter.current / 10, 0, UINT16_MAX));    // 10mA steps
                sbufWriteU16(dst, constrain(meter.capacity, 0, UINT16_MAX));        // mAh consumed
            }
        }
        break;
    }

    case MSP_VOLTAGE_METER_CONFIG:
        // Number of Voltage meters to follow
        sbufWriteU8(dst, MAX_VOLTAGE_SENSOR_ADC);
        // Voltage meters using ADC sensors
        for (int i = 0; i < MAX_VOLTAGE_SENSOR_ADC; i++) {
            sbufWriteU8(dst, 7);                                        // Frame length
            sbufWriteU8(dst, voltageSensorToMeterMap[i]);               // Meter id
            sbufWriteU8(dst, VOLTAGE_SENSOR_TYPE_ADC);                  // Meter type
            sbufWriteU16(dst, voltageSensorADCConfig(i)->scale);
            sbufWriteU16(dst, voltageSensorADCConfig(i)->divider);
            sbufWriteU8(dst, voltageSensorADCConfig(i)->divmul);
        }
        // Other voltage meter types go here
        break;

    case MSP_CURRENT_METER_CONFIG:
        // Number of Current meters to follow
        sbufWriteU8(dst, MAX_CURRENT_SENSOR_ADC);
        // Current meters using ADC sensors
        for (int i = 0; i < MAX_CURRENT_SENSOR_ADC; i++) {
            sbufWriteU8(dst, 6);                                            // Frame length
            sbufWriteU8(dst, currentSensorToMeterMap[i]);                   // Meter id
            sbufWriteU8(dst, CURRENT_SENSOR_TYPE_ADC);                      // Meter type
            sbufWriteU16(dst, currentSensorADCConfig(i)->scale);
            sbufWriteU16(dst, currentSensorADCConfig(i)->offset);
        }
        // Other current meter types go here
        break;

    case MSP_BATTERY_CONFIG:
        // Legacy fields: values of the active battery profile
        sbufWriteU16(dst, getBatteryCapacity());
        sbufWriteU8(dst, getBatteryProfileCellCount());
        sbufWriteU8(dst, batteryConfig()->voltageMeterSource);
        sbufWriteU8(dst, batteryConfig()->currentMeterSource);
        sbufWriteU16(dst, getBatteryMinCellVoltage());
        sbufWriteU16(dst, getBatteryMaxCellVoltage());
        sbufWriteU16(dst, getBatteryFullCellVoltage());
        sbufWriteU16(dst, getBatteryWarningCellVoltage());
        sbufWriteU8(dst, batteryConfig()->lvcPercentage);
        sbufWriteU8(dst, batteryConfig()->consumptionWarningPercentage);
        // All battery profiles
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU16(dst, batteryConfig()->batteryCapacity[i]);
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU8(dst, batteryConfig()->batteryCellCount[i]);
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU16(dst, batteryConfig()->vbatmincellvoltage[i]);
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU16(dst, batteryConfig()->vbatmaxcellvoltage[i]);
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU16(dst, batteryConfig()->vbatfullcellvoltage[i]);
        for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
            sbufWriteU16(dst, batteryConfig()->vbatwarningcellvoltage[i]);
        break;

    case MSP_BATTERY_PROFILE:
        sbufWriteU8(dst, batteryConfig()->batteryProfile); // The active battery profile
        break;

    case MSP_OSD_CONFIG: {
#define OSD_FLAGS_OSD_FEATURE           (1 << 0)
//#define OSD_FLAGS_OSD_SLAVE             (1 << 1)
#define OSD_FLAGS_RESERVED_1            (1 << 2)
#define OSD_FLAGS_OSD_HARDWARE_FRSKYOSD (1 << 3)
#define OSD_FLAGS_OSD_HARDWARE_MAX_7456 (1 << 4)
#define OSD_FLAGS_OSD_DEVICE_DETECTED   (1 << 5)

        uint8_t osdFlags = 0;
#if defined(USE_OSD)
        osdFlags |= OSD_FLAGS_OSD_FEATURE;

        osdDisplayPortDevice_e deviceType;
        displayPort_t *osdDisplayPort = osdGetDisplayPort(&deviceType);
        bool displayIsReady = osdDisplayPort && displayCheckReady(osdDisplayPort, true);
        switch (deviceType) {
        case OSD_DISPLAYPORT_DEVICE_MAX7456:
            osdFlags |= OSD_FLAGS_OSD_HARDWARE_MAX_7456;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
        case OSD_DISPLAYPORT_DEVICE_FRSKYOSD:
            osdFlags |= OSD_FLAGS_OSD_HARDWARE_FRSKYOSD;
            if (displayIsReady) {
                osdFlags |= OSD_FLAGS_OSD_DEVICE_DETECTED;
            }

            break;
        default:
            break;
        }
#endif
        sbufWriteU8(dst, osdFlags);

#ifdef USE_MAX7456
        // send video system (AUTO/PAL/NTSC)
        sbufWriteU8(dst, vcdProfile()->video_system);
#else
        sbufWriteU8(dst, 0);
#endif

#ifdef USE_OSD
        // OSD specific, not applicable to OSD slaves.

        // Configuration
        sbufWriteU8(dst, osdConfig()->units);

        // Alarms
        sbufWriteU8(dst, osdConfig()->rssi_alarm);
        sbufWriteU16(dst, osdConfig()->cap_alarm);

        // Reuse old timer alarm (U16) as OSD_ITEM_COUNT
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, OSD_ITEM_COUNT);

        sbufWriteU16(dst, osdConfig()->alt_alarm);

        // Element position and visibility
        for (int i = 0; i < OSD_ITEM_COUNT; i++) {
            sbufWriteU16(dst, osdElementConfig()->item_pos[i]);
        }

        // Post flight statistics
        sbufWriteU8(dst, OSD_STAT_COUNT);
        for (int i = 0; i < OSD_STAT_COUNT; i++ ) {
            sbufWriteU8(dst, osdStatGetState(i));
        }

        // Timers
        sbufWriteU8(dst, OSD_TIMER_COUNT);
        for (int i = 0; i < OSD_TIMER_COUNT; i++) {
            sbufWriteU16(dst, osdConfig()->timers[i]);
        }

        // Enabled warnings
        // Send low word first for backwards compatibility (API < 1.41)
        sbufWriteU16(dst, (uint16_t)(osdConfig()->enabledWarnings & 0xFFFF));
        // API >= 1.41
        // Send the warnings count and 32bit enabled warnings flags.
        // Add currently active OSD profile (0 indicates OSD profiles not available).
        // Add OSD stick overlay mode (0 indicates OSD stick overlay not available).
        sbufWriteU8(dst, OSD_WARNING_COUNT);
        sbufWriteU32(dst, osdConfig()->enabledWarnings);

#ifdef USE_OSD_PROFILES
        sbufWriteU8(dst, OSD_PROFILE_COUNT);            // available profiles
        sbufWriteU8(dst, osdConfig()->osdProfileIndex); // selected profile
#else
        // If the feature is not available there is only 1 profile and it's always selected
        sbufWriteU8(dst, 1);
        sbufWriteU8(dst, 1);
#endif // USE_OSD_PROFILES

#ifdef USE_OSD_STICK_OVERLAY
        sbufWriteU8(dst, osdConfig()->overlay_radio_mode);
#else
        sbufWriteU8(dst, 0);
#endif // USE_OSD_STICK_OVERLAY

        // API >= 1.43
        // Add the camera frame element width/height
        sbufWriteU8(dst, osdConfig()->camera_frame_width);
        sbufWriteU8(dst, osdConfig()->camera_frame_height);

#endif // USE_OSD
        break;
    }

    case MSP_EXPERIMENTAL:
        /*
         * Send your experimental parameters to LUA. Like:
         *
         * sbufWriteU8(dst, currentPidProfile->yourFancyParameterA);
         * sbufWriteU8(dst, currentPidProfile->yourFancyParameterB);
         */
        break;

    default:
        return false;
    }
    return true;
}

#ifdef USE_TUNE_ADVISOR
static uint16_t mspSatU16(uint32_t value)
{
    return MIN(value, (uint32_t)UINT16_MAX);
}

// Ratio x1000 as a signed 16-bit value on the wire
static uint16_t mspRatio(float value)
{
    return (uint16_t)(int16_t)constrain(lrintf(value * 1000), INT16_MIN, INT16_MAX);
}

// A value x scale in one byte, unsigned or signed, saturated to the byte's range
static uint8_t mspScaledU8(float value, float scale)
{
    return (uint8_t)constrain(lrintf(value * scale), 0, UINT8_MAX);
}

static uint8_t mspScaledS8(float value, float scale)
{
    return (uint8_t)(int8_t)constrain(lrintf(value * scale), INT8_MIN, INT8_MAX);
}

// P, F and B (0..PID_GAIN_MAX) in 10 bits each: bits 0-9, 10-19 and 20-29
static uint32_t mspPackGains(uint16_t p, uint16_t f, uint16_t b)
{
    return (uint32_t)MIN(p, 1023) | ((uint32_t)MIN(f, 1023) << 10) | ((uint32_t)MIN(b, 1023) << 20);
}
#endif

static bool mspProcessOutCommand(int16_t cmdMSP, sbuf_t *dst)
{
    bool unsupportedCommand = false;

    switch (cmdMSP) {
    case MSP_STATUS:
        {
            sbufWriteU16(dst, getTaskDeltaTimeUs(TASK_PID) * pidConfig()->pid_process_denom);
            sbufWriteU16(dst, getTaskDeltaTimeUs(TASK_GYRO));

            sbufWriteU16(dst, sensors(SENSOR_ACC) << 0 |
                              sensors(SENSOR_BARO) << 1 |
                              sensors(SENSOR_MAG) << 2 |
                              sensors(SENSOR_GPS) << 3 |
                              sensors(SENSOR_RANGEFINDER) << 4 |
                              sensors(SENSOR_GYRO) << 5);

            boxBitmask_t flightModeFlags;
            packFlightModeFlags(&flightModeFlags);
            sbufWriteData(dst, &flightModeFlags, 4);

            sbufWriteU8(dst, 0); // compat: profile number

            sbufWriteU16(dst, getMaxRealTimeLoad());
            sbufWriteU16(dst, getAverageCPULoad());

            sbufWriteU8(dst, 0); // compat: extra flight mode flags count

            sbufWriteU8(dst, ARMING_DISABLE_FLAGS_COUNT);
            sbufWriteU32(dst, getArmingDisableFlags());

            sbufWriteU8(dst, getRebootRequired());
            sbufWriteU8(dst, systemConfig()->configurationState);

            sbufWriteU8(dst, getCurrentPidProfileIndex());
            sbufWriteU8(dst, PID_PROFILE_COUNT);
            sbufWriteU8(dst, getCurrentControlRateProfileIndex());
            sbufWriteU8(dst, CONTROL_RATE_PROFILE_COUNT);

            sbufWriteU8(dst, getMotorCount());
#ifdef USE_SERVOS
            // Check if bus servos are actually configured
            if (hasBusServosConfigured()) {
                // When bus servos are configured, report configured PWM servos + all bus servos
                sbufWriteU8(dst, getServoCount() + BUS_SERVO_CHANNELS);
            } else {
                // When bus servos are not configured, only report PWM servos
                sbufWriteU8(dst, getServoCount());
            }
#else
            sbufWriteU8(dst, 0);
#endif
            sbufWriteU8(dst, getGyroDetectionFlags());
        }
        break;

    case MSP_RAW_IMU:
        {
#if defined(USE_ACC)
            // Hack scale due to choice of units for sensor data in multiwii

            float scale;
            if (acc.dev.acc_1G == 2731){
                scale = 16/3.0;
            } else if (acc.dev.acc_1G > 512 * 4) {
                scale = 8;
            } else if (acc.dev.acc_1G > 512 * 2) {
                scale = 4;
            } else if (acc.dev.acc_1G >= 512) {
                scale = 2;
            } else {
                scale = 1;
            }
#endif

            for (int i = 0; i < 3; i++) {
#if defined(USE_ACC)
                sbufWriteU16(dst, lrintf(acc.accADC[i] / scale));
#else
                sbufWriteU16(dst, 0);
#endif
            }
            for (int i = 0; i < 3; i++) {
                sbufWriteU16(dst, gyroRateDps(i));
            }
            for (int i = 0; i < 3; i++) {
#if defined(USE_MAG)
                sbufWriteU16(dst, lrintf(mag.magADC[i]));
#else
                sbufWriteU16(dst, 0);
#endif
            }
        }
        break;

    case MSP_NAME:
        {
            const int nameLen = strlen(pilotConfig()->name);
            for (int i = 0; i < nameLen; i++) {
                sbufWriteU8(dst, pilotConfig()->name[i]);
            }
        }
        break;

    case MSP_PILOT_CONFIG:
        // Introduced in MSP API 12.7
        sbufWriteU8(dst, pilotConfig()->modelId);
        sbufWriteU8(dst, pilotConfig()->modelParam1Type);
        sbufWriteU16(dst, pilotConfig()->modelParam1Value);
        sbufWriteU8(dst, pilotConfig()->modelParam2Type);
        sbufWriteU16(dst, pilotConfig()->modelParam2Value);
        sbufWriteU8(dst, pilotConfig()->modelParam3Type);
        sbufWriteU16(dst, pilotConfig()->modelParam3Value);
        // Introduced in MSP API 12.9
        sbufWriteU32(dst, pilotConfig()->modelFlags);
        break;

    case MSP_FLIGHT_STATS:
        // Introduced in MSP API 12.9
        sbufWriteU32(dst, statsConfig()->stats_total_flights);
        sbufWriteU32(dst, statsConfig()->stats_total_time_s);
        sbufWriteU32(dst, statsConfig()->stats_total_dist_m);
        sbufWriteS8(dst, statsConfig()->stats_min_armed_time_s);
        break;

#ifdef USE_SERVOS
    case MSP_SERVO:
        // Check if bus servos are actually configured
        if (hasBusServosConfigured()) {
            // When bus servos are configured, send configured PWM servo outputs + all bus servo outputs
            // Skip unconfigured PWM servos between getServoCount() and BUS_SERVO_OFFSET
            const uint8_t pwmServoCount = getServoCount();
            
            // Send configured PWM servo outputs (S1-Sn where n = getServoCount())
            for (int i = 0; i < pwmServoCount; i++) {
                sbufWriteU16(dst, getServoOutput(i));
            }
            
            // Send all bus servo outputs (S9-S26)
            // Note: Unconfigured PWM servo outputs between pwmServoCount and BUS_SERVO_OFFSET are skipped
            for (int i = BUS_SERVO_OFFSET; i < BUS_SERVO_OFFSET + BUS_SERVO_CHANNELS; i++) {
                sbufWriteU16(dst, getServoOutput(i));
            }
        } else {
            // When bus servos are not configured, send all servo outputs
            for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
                sbufWriteU16(dst, getServoOutput(i));
            }
        }
        break;

    case MSP_SERVO_CONFIGURATIONS:
        // Check if bus servos are actually configured
        if (hasBusServosConfigured()) {
            // When bus servos are configured, send configured PWM servos + all bus servos
            // Skip unconfigured PWM servos between getServoCount() and BUS_SERVO_OFFSET
            const uint8_t pwmServoCount = getServoCount();
            const uint8_t totalCount = pwmServoCount + BUS_SERVO_CHANNELS;
            sbufWriteU8(dst, totalCount);

            // Send configured PWM servos (S1-Sn where n = getServoCount())
            for (int i = 0; i < pwmServoCount; i++) {
                sbufWriteU16(dst, servoParams(i)->mid);
                sbufWriteU16(dst, servoParams(i)->min);
                sbufWriteU16(dst, servoParams(i)->max);
                sbufWriteU16(dst, servoParams(i)->rneg);
                sbufWriteU16(dst, servoParams(i)->rpos);
                sbufWriteU16(dst, servoParams(i)->rate);
                sbufWriteU16(dst, servoParams(i)->speed);
                sbufWriteU16(dst, servoParams(i)->flags);
            }

            // Send all bus servos (S9-S26)
            // Note: Unconfigured PWM servos between pwmServoCount and BUS_SERVO_OFFSET are skipped
            for (int i = BUS_SERVO_OFFSET; i < BUS_SERVO_OFFSET + BUS_SERVO_CHANNELS; i++) {
                sbufWriteU16(dst, servoParams(i)->mid);
                sbufWriteU16(dst, servoParams(i)->min);
                sbufWriteU16(dst, servoParams(i)->max);
                sbufWriteU16(dst, servoParams(i)->rneg);
                sbufWriteU16(dst, servoParams(i)->rpos);
                sbufWriteU16(dst, servoParams(i)->rate);
                sbufWriteU16(dst, servoParams(i)->speed);
                sbufWriteU16(dst, servoParams(i)->flags);
            }
        } else {
            // When bus servos are not configured, only send PWM servo configs
            sbufWriteU8(dst, getServoCount());

            for (int i = 0; i < getServoCount(); i++) {
                sbufWriteU16(dst, servoParams(i)->mid);
                sbufWriteU16(dst, servoParams(i)->min);
                sbufWriteU16(dst, servoParams(i)->max);
                sbufWriteU16(dst, servoParams(i)->rneg);
                sbufWriteU16(dst, servoParams(i)->rpos);
                sbufWriteU16(dst, servoParams(i)->rate);
                sbufWriteU16(dst, servoParams(i)->speed);
                sbufWriteU16(dst, servoParams(i)->flags);
            }
        }
        break;

    case MSP_SERVO_OVERRIDE:
        for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            sbufWriteU16(dst, getServoOverride(i));
        }
        break;
#endif

    case MSP_MOTOR:
        for (int i = 0; i < 8; i++) {
#ifdef USE_MOTOR
            if (i < getMotorCount() && motorIsEnabled() && motorIsMotorEnabled(i)) {
                const int16_t throttle = getMotorOutput(i);
                if (throttle < 0)
                    sbufWriteU16(dst, throttle - 1000);
                else
                    sbufWriteU16(dst, throttle + 1000); // compat: BLHeli
            }
            else
#endif
                sbufWriteU16(dst, 0); // zero means motor disabled
        }
        break;

    case MSP_MOTOR_OVERRIDE:
        for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
#ifdef USE_MOTOR
            if (i < getMotorCount())
                sbufWriteU16(dst, getMotorOverride(i));
            else
#endif
                sbufWriteU16(dst, 0);
        }
        break;

    case MSP_MOTOR_TELEMETRY:
        sbufWriteU8(dst, getMotorCount());
        for (unsigned i = 0; i < getMotorCount(); i++) {
            uint32_t motorRpm = 0;
            uint16_t errorRatio = 0;
            uint16_t escVoltage = 0;       // 1mV per unit
            uint16_t escCurrent = 0;       // 1mA per unit
            uint16_t escConsumption = 0;   // mAh
            uint16_t escTemperature = 0;   // 0.1C
            uint16_t escTemperature2 = 0;  // 0.1C

#ifdef USE_ESC_SENSOR
            if (featureIsEnabled(FEATURE_ESC_SENSOR)) {
                escSensorData_t *escData = getEscSensorData(i);
                if (escData && escData->age <= ESC_BATTERY_AGE_MAX) {
                    motorRpm = calcMotorRPM(i, escData->erpm);
                    escVoltage = escData->voltage;
                    escCurrent = escData->current;
                    escConsumption = escData->consumption;
                    escTemperature = escData->temperature;
                    escTemperature2 = escData->temperature2;
                }
            }
#endif

#ifdef USE_DSHOT_TELEMETRY
            if (motorConfig()->dev.useDshotTelemetry) {
                if (isDshotMotorTelemetryActive(i)) {
                    motorRpm = calcMotorRPM(i, getDshotTelemetry(i));
#ifdef USE_DSHOT_TELEMETRY_STATS
                    errorRatio = getDshotTelemetryMotorInvalidPercent(i);
#endif
                }
            }
#endif

#ifdef USE_FREQ_SENSOR
            if (featureIsEnabled(FEATURE_FREQ_SENSOR) && isFreqSensorPortInitialized(i)) {
                motorRpm = calcMotorRPM(i, getFreqSensorRPM(i));
            }
#endif

            if (isMotorRpmSourceActive(i))
                motorRpm = getMotorRPM(i);

            sbufWriteU32(dst, motorRpm);
            sbufWriteU16(dst, errorRatio);
            sbufWriteU16(dst, escVoltage);
            sbufWriteU16(dst, escCurrent);
            sbufWriteU16(dst, escConsumption);
            sbufWriteU16(dst, escTemperature);
            sbufWriteU16(dst, escTemperature2);
        }
        break;

    case MSP_FREQ_SENSOR_STATUS:
        // Lets the RPM sensor wiring be checked by turning the shaft by hand,
        // below the frequency the RPM reading starts at
#ifdef USE_FREQ_SENSOR
        sbufWriteU8(dst, FREQ_SENSOR_PORT_COUNT);
        for (int i = 0; i < FREQ_SENSOR_PORT_COUNT; i++) {
            const bool active = featureIsEnabled(FEATURE_FREQ_SENSOR) && isFreqSensorPortInitialized(i);
            uint8_t flags = 0;
            if (active) {
                flags |= BIT(0);
                if (getFreqSensorPinState(i))
                    flags |= BIT(1);
            }
            sbufWriteU8(dst, flags);
            sbufWriteU16(dst, active ? getFreqSensorEdgeCount(i) : 0);
        }
#else
        sbufWriteU8(dst, 0);
#endif
        break;

#ifdef USE_VTX_COMMON
    case MSP2_GET_VTX_DEVICE_STATUS:
        {
            const vtxDevice_t *vtxDevice = vtxCommonDevice();
            vtxCommonSerializeDeviceStatus(vtxDevice, dst);
        }
        break;
#endif

#ifdef USE_OSD
    case MSP2_GET_OSD_WARNINGS:
        {
            bool isBlinking;
            uint8_t displayAttr;
            char warningsBuffer[OSD_FORMAT_MESSAGE_BUFFER_SIZE];

            renderOsdWarning(warningsBuffer, &isBlinking, &displayAttr);
            const uint8_t warningsLen = strlen(warningsBuffer);

            if (isBlinking) {
                displayAttr |= DISPLAYPORT_ATTR_BLINK;
            }
            sbufWriteU8(dst, displayAttr);  // see displayPortAttr_e
            sbufWriteU8(dst, warningsLen);  // length byte followed by the actual characters
            for (unsigned i = 0; i < warningsLen; i++) {
                sbufWriteU8(dst, warningsBuffer[i]);
            }
            break;
        }
#endif

#ifdef USE_SMARTFUEL
    case MSP2_GET_SMARTFUEL_CONFIG:
        sbufWriteU8(dst, batteryConfig()->smartfuel_mode);
        sbufWriteU8(dst, batteryConfig()->smartfuel_voltage_drop_rate);
        sbufWriteU8(dst, batteryConfig()->smartfuel_charge_drop_rate);
        sbufWriteU8(dst, batteryConfig()->smartfuel_sag_gain);
        break;
#endif

#if defined(USE_FBUS_MASTER) || defined(USE_SPORT_MASTER)
    case MSP2_GET_FBUS_SENSORS: {
        const uint8_t count = fbusSensorGetObservedCount();
        sbufWriteU8(dst, count);

        for (uint8_t i = 0; i < count; i++) {
            const fbusObservedSensor_t *sensor = fbusSensorGetObserved(i);
            if (!sensor) {
                break;
            }

            sbufWriteU8(dst, sensor->physicalId);
            sbufWriteU8(dst, sensor->source);
            sbufWriteU8(dst, fbusSensorIsForwarded(sensor->physicalId) ? 1 : 0);
            sbufWriteU32(dst, sensor->packetCount);

            // Mirror the CLI's "ID_XXX" fallback for unnamed physical IDs so
            // both surfaces show identical sensor names.
            const char *sensorName = fbusSensorGetName(sensor->physicalId);
            char nameBuffer[17];
            if (strcmp(sensorName, "UNKNOWN") == 0) {
                tfp_sprintf(nameBuffer, "ID_%u", sensor->physicalId);
                sensorName = nameBuffer;
            }
            const uint8_t nameLen = (uint8_t)strlen(sensorName);
            sbufWriteU8(dst, nameLen);
            sbufWriteData(dst, sensorName, nameLen);

            sbufWriteU8(dst, sensor->appIdCount);
            for (uint8_t j = 0; j < sensor->appIdCount; j++) {
                sbufWriteU16(dst, sensor->appIds[j]);
            }
        }
        break;
    }
    case MSP2_GET_FBUS_SENSORS_STATUS: {
        // Latest decoded value from each sensor type the driver understands.
        // Each block starts with a flags byte: 0 means no fresh data (nothing
        // within the last second), and its fields are then sent as zero.
        // Same layout as Wingflight's MSP2_WING_FBUS_SENSORS_STATUS; the GPS
        // satellite count and second ESC temperature, which this driver does
        // not decode, are sent as zero.
        sbufWriteU8(dst, 1); // payload version

        fbusGpsData_t gps;
        fbusSensorGetGpsData(&gps);
        uint8_t gpsFlags = 0;
        // Any fresh GPS field counts, not only position (which
        // fbusSensorHasGpsData() requires for navigation), so fields sent
        // before a position fix still show.
        if (gps.lastUpdateUs > 0 && cmpTimeUs(micros(), gps.lastUpdateUs) < 1000000) {
            gpsFlags = (gps.hasPosition ? BIT(0) : 0) |
                       (gps.hasAltitude ? BIT(1) : 0) |
                       (gps.hasSpeed    ? BIT(2) : 0) |
                       (gps.hasCourse   ? BIT(3) : 0) |
                       (gps.hasTime     ? BIT(5) : 0) |
                       (gps.hasDate     ? BIT(6) : 0);
        }
        if (!gpsFlags) {
            memset(&gps, 0, sizeof(gps));
        }
        sbufWriteU8(dst, gpsFlags);
        sbufWriteS32(dst, gps.latitude);
        sbufWriteS32(dst, gps.longitude);
        sbufWriteS32(dst, gps.altitudeCm);
        sbufWriteU32(dst, gps.speedMilliKnots);
        sbufWriteU16(dst, gps.courseDeg);
        sbufWriteU8(dst, 0); // satellites, not decoded
        sbufWriteU8(dst, gps.time.hours);
        sbufWriteU8(dst, gps.time.minutes);
        sbufWriteU8(dst, gps.time.seconds);
        sbufWriteU8(dst, gps.date.day);
        sbufWriteU8(dst, gps.date.month);
        sbufWriteU16(dst, gps.date.year);

        fbusCurrentData_t current;
        fbusSensorGetCurrentData(&current);
        uint8_t currentFlags = 0;
        if (fbusSensorHasCurrentData()) {
            currentFlags = (current.hasCurrent              ? BIT(0) : 0) |
                           (current.hasVoltage              ? BIT(1) : 0) |
                           (current.hasHighPrecisionCurrent ? BIT(2) : 0);
        }
        if (!currentFlags) {
            memset(&current, 0, sizeof(current));
        }
        sbufWriteU8(dst, currentFlags);
        sbufWriteU32(dst, current.currentDeciAmps);
        sbufWriteU32(dst, current.voltageCentiVolts);
        sbufWriteU16(dst, current.currentMilliAmps);

        fbusFlvssData_t flvss;
        fbusSensorGetFlvssData(&flvss);
        const bool hasFlvss = fbusSensorHasFlvssData();
        const uint8_t cellCount = hasFlvss ? MIN(flvss.cellCount, FBUS_FLVSS_MAX_CELLS) : 0;
        sbufWriteU8(dst, hasFlvss ? BIT(0) : 0);
        sbufWriteU8(dst, cellCount);
        for (uint8_t i = 0; i < cellCount; i++) {
            sbufWriteU16(dst, flvss.cellVoltageCentiVolts[i]);
        }
        sbufWriteU32(dst, hasFlvss ? flvss.voltageCentiVolts : 0);

        // Shared by FrSky ESC sensors and the FrSky RPM sensor
        fbusEscData_t esc;
        fbusSensorGetEscData(&esc);
        uint8_t escFlags = 0;
        if (fbusSensorHasEscData()) {
            escFlags = (esc.hasPower       ? BIT(0) : 0) |
                       (esc.hasRpm         ? BIT(1) : 0) |
                       (esc.hasConsumption ? BIT(2) : 0) |
                       (esc.hasTemperature ? BIT(3) : 0);
        }
        if (!escFlags) {
            memset(&esc, 0, sizeof(esc));
        }
        sbufWriteU8(dst, escFlags);
        sbufWriteU16(dst, esc.voltageCentiVolts);
        sbufWriteU16(dst, esc.currentCentiAmps);
        sbufWriteU32(dst, esc.erpm);
        sbufWriteU16(dst, esc.consumptionMah);
        sbufWriteU8(dst, esc.temperatureDegC);
        sbufWriteU8(dst, 0); // second temperature, not decoded

        fbusServoData_t servo;
        fbusSensorGetServoData(&servo);
        const bool hasServo = fbusSensorHasServoData();
        if (!hasServo) {
            memset(&servo, 0, sizeof(servo));
        }
        sbufWriteU8(dst, hasServo ? BIT(0) : 0);
        sbufWriteU16(dst, servo.currentDeciAmps);
        sbufWriteU16(dst, servo.voltageDeciVolts);
        sbufWriteU16(dst, servo.temperatureDegC);
        break;
    }
#endif

#ifdef USE_FBUS_MASTER
    case MSP2_GET_FBUS_MASTER_CONFIG: {
        sbufWriteU8(dst, 1); // payload version -- only the forwarding slots so far
        for (int i = 0; i < FBUS_MASTER_MAX_FORWARDED_SENSORS; i++) {
            sbufWriteU8(dst, fbusMasterConfig()->forwardedSensors[i]);
        }
        break;
    }
#endif

#ifdef USE_SRXL2_ESC
    case MSP2_GET_SRXL2_ESC_CONFIG:
        // Payload version 1: the SRXL2 ESC bus settings (pg/srxl2_esc.h).
        // throttle_rate_hz is the rate in effect (the driver writes it back from
        // the motor PWM rate it follows); the other two are read at init, so a
        // change takes effect after the save and reboot the Motors tab already does.
        sbufWriteU8(dst, 1); // payload version
        sbufWriteU16(dst, srxl2escConfig()->throttle_rate_hz);
        sbufWriteU8(dst, srxl2escConfig()->telem_interval_frames);
        sbufWriteU8(dst, srxl2escConfig()->motor2_channel); // 0 = off, 2..32
        break;
#endif

    case MSP2_GET_AUX_CHANNEL_NAMES:
        sbufWriteU8(dst, MAX_AUX_CHANNEL_COUNT);
        sbufWriteU8(dst, AUX_CHANNEL_NAME_LENGTH);
        for (int i = 0; i < MAX_AUX_CHANNEL_COUNT; i++) {
            sbufWriteData(dst, auxChannelNames(i)->name, AUX_CHANNEL_NAME_LENGTH);
        }
        break;

#ifdef USE_CRSF_SENSORS
    case MSP2_GET_CRSF_SENSORS_STATUS: {
        // Read-only diagnostics for the configurator's CRSF Sensors debug page
        // (mirrors MSP2_GET_FBUS_SENSORS' role for the FBUS/S.Port bus): link
        // health counters plus the latest decoded value from every frame type
        // this driver understands.
        crsfSensorsDebugStats_t stats;
        crsfSensorsGetDebugStats(&stats);

        sbufWriteU8(dst, 1); // payload version
        sbufWriteU8(dst, crsfSensorsIsEnabled() ? 1 : 0);
        sbufWriteU32(dst, stats.rxByteCount);
        sbufWriteU32(dst, stats.rxSyncCount);
        sbufWriteU32(dst, stats.rxCrcOkCount);
        sbufWriteU32(dst, stats.rxCrcFailCount);
        sbufWriteU8(dst, stats.lastFrameType);
        sbufWriteU8(dst, stats.lastFrameLength);

        crsfSensorsGpsData_t gps;
        const bool hasGps = crsfSensorsGetGpsData(&gps);
        sbufWriteU8(dst, hasGps ? 1 : 0);
        sbufWriteS32(dst, hasGps ? gps.latitude : 0);
        sbufWriteS32(dst, hasGps ? gps.longitude : 0);
        sbufWriteU16(dst, hasGps ? gps.groundspeedCmS : 0);
        sbufWriteU16(dst, hasGps ? gps.headingDeg10 : 0);
        sbufWriteS32(dst, hasGps ? gps.altitudeCm : 0);
        sbufWriteU8(dst, hasGps ? gps.satellites : 0);

        crsfSensorsBatteryData_t battery;
        const bool hasBattery = crsfSensorsGetBatteryData(&battery);
        sbufWriteU8(dst, hasBattery ? 1 : 0);
        sbufWriteU32(dst, hasBattery ? battery.voltageMv : 0);
        sbufWriteU32(dst, hasBattery ? battery.currentMa : 0);
        sbufWriteU32(dst, hasBattery ? battery.capacityMah : 0);
        sbufWriteU8(dst, hasBattery ? battery.remainingPct : 0);

        crsfSensorsBaroData_t baro;
        const bool hasBaro = crsfSensorsGetBaroData(&baro);
        sbufWriteU8(dst, hasBaro ? 1 : 0);
        sbufWriteS32(dst, hasBaro ? baro.altitudeCm : 0);
        sbufWriteS16(dst, hasBaro ? baro.verticalSpeedCmS : 0);

        crsfSensorsCellsData_t cells;
        const bool hasCells = crsfSensorsGetCellsData(&cells);
        sbufWriteU8(dst, hasCells ? 1 : 0);
        sbufWriteU8(dst, hasCells ? cells.cellCount : 0);
        if (hasCells) {
            for (uint8_t i = 0; i < cells.cellCount; i++) {
                sbufWriteU16(dst, cells.cellVoltageMv[i]);
            }
        }
        sbufWriteU32(dst, hasCells ? cells.totalVoltageMv : 0);

        crsfSensorsRpmData_t rpm;
        const bool hasRpm = crsfSensorsGetRpmData(&rpm);
        sbufWriteU8(dst, hasRpm ? 1 : 0);
        sbufWriteU8(dst, hasRpm ? rpm.rpmCount : 0);
        if (hasRpm) {
            for (uint8_t i = 0; i < rpm.rpmCount; i++) {
                sbufWriteS32(dst, rpm.rpmValues[i]);
            }
        }
        break;
    }
#endif

    case MSP_RC:
        for (int i = 0; i < activeRcChannelCount; i++) {
            sbufWriteU16(dst, (int16_t)rcInput[i]);
        }
        break;

    case MSP_RC_COMMAND:
        for (int i = 0; i < CONTROL_CHANNEL_COUNT; i++) {
            // Try to round more "visually correct"
            sbufWriteU16(dst, (int16_t)roundf(rcCommand[i]));
        }
        break;

    case MSP_RX_CHANNELS:
        for (int i = 0; i < activeRcChannelCount; i++) {
            sbufWriteU16(dst, (int16_t)rcRawChannel[i]);
        }
        break;

    case MSP_SETPOINT:
        for (int i = 0; i < 4; i++) {
            sbufWriteS16(dst, lrintf(getSetpoint(i) * 10));
        }
        break;

    case MSP_ATTITUDE:
        sbufWriteU16(dst, attitude.values.roll);
        sbufWriteU16(dst, attitude.values.pitch);
        sbufWriteU16(dst, DECIDEGREES_TO_DEGREES(attitude.values.yaw));
        break;

    case MSP_ALTITUDE:
        sbufWriteU32(dst, getEstimatedAltitudeCm());
#ifdef USE_VARIO
        sbufWriteU16(dst, getEstimatedVarioCms());
#else
        sbufWriteU16(dst, 0);
#endif
        break;

    case MSP_SONAR_ALTITUDE:
#if defined(USE_RANGEFINDER)
        sbufWriteU32(dst, rangefinderGetLatestAltitude());
#else
        sbufWriteU32(dst, 0);
#endif
        break;

    case MSP_BOARD_ALIGNMENT_CONFIG:
        sbufWriteU16(dst, boardAlignment()->rollDegrees);
        sbufWriteU16(dst, boardAlignment()->pitchDegrees);
        sbufWriteU16(dst, boardAlignment()->yawDegrees);
        break;

    case MSP_DEBUG_CONFIG:
        sbufWriteU8(dst, DEBUG_COUNT);
        sbufWriteU8(dst, DEBUG_VALUE_COUNT);
        sbufWriteU8(dst, systemConfig()->debug_mode);
        sbufWriteU8(dst, systemConfig()->debug_axis);
        break;

    case MSP_ARMING_CONFIG:
        sbufWriteU8(dst, armingConfig()->auto_disarm_delay);
        break;

    case MSP_RC_TUNING:
        sbufWriteU8(dst, currentControlRateProfile->rates_type);
        for (int i = 0; i < 4; i++) {
            sbufWriteU8(dst, currentControlRateProfile->rcRates[i]);
            sbufWriteU8(dst, currentControlRateProfile->rcExpo[i]);
            sbufWriteU8(dst, currentControlRateProfile->sRates[i]);
            sbufWriteU8(dst, currentControlRateProfile->response_time[i]);
            sbufWriteU16(dst, currentControlRateProfile->accel_limit[i]);
        }
        for (int i = 0; i < 4; i++) {
            sbufWriteU8(dst, currentControlRateProfile->setpoint_boost_gain[i]);
            sbufWriteU8(dst, currentControlRateProfile->setpoint_boost_cutoff[i]);
        }
        sbufWriteU8(dst, currentControlRateProfile->yaw_dynamic_ceiling_gain);
        sbufWriteU8(dst, currentControlRateProfile->yaw_dynamic_deadband_gain);
        sbufWriteU8(dst, currentControlRateProfile->yaw_dynamic_deadband_filter);
        sbufWriteU8(dst, currentControlRateProfile->cyclic_ring);
        sbufWriteU8(dst, currentControlRateProfile->cyclic_polar);
        break;

    case MSP_PID_TUNING:
        for (int i = 0; i < PID_AXIS_COUNT; i++) {
            sbufWriteU16(dst, currentPidProfile->pid[i].P);
            sbufWriteU16(dst, currentPidProfile->pid[i].I);
            sbufWriteU16(dst, currentPidProfile->pid[i].D);
            sbufWriteU16(dst, currentPidProfile->pid[i].F);
        }
        for (int i = 0; i < PID_AXIS_COUNT; i++) {
            sbufWriteU16(dst, currentPidProfile->pid[i].B);
        }
        for (int i = 0; i < CYCLIC_AXIS_COUNT; i++) {
            sbufWriteU16(dst, currentPidProfile->pid[i].O);
        }
        break;

    case MSP_MODE_RANGES:
        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            sbufWriteU8(dst, box->permanentId);
            sbufWriteU8(dst, mac->auxChannelIndex);
            sbufWriteU8(dst, mac->range.startStep);
            sbufWriteU8(dst, mac->range.endStep);
        }
        break;

    case MSP_MODE_RANGES_EXTRA:
        sbufWriteU8(dst, MAX_MODE_ACTIVATION_CONDITION_COUNT);          // prepend number of EXTRAs array elements

        for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            const modeActivationCondition_t *mac = modeActivationConditions(i);
            const box_t *box = findBoxByBoxId(mac->modeId);
            const box_t *linkedBox = findBoxByBoxId(mac->linkedTo);
            sbufWriteU8(dst, box->permanentId);     // each element is aligned with MODE_RANGES by the permanentId
            sbufWriteU8(dst, mac->modeLogic);
            sbufWriteU8(dst, linkedBox->permanentId);
        }
        break;

    case MSP_ADJUSTMENT_RANGES:
        for (int i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
            const adjustmentRange_t *adjRange = adjustmentRanges(i);
            sbufWriteU8(dst, adjRange->function);
            sbufWriteU8(dst, adjRange->enaChannel);
            sbufWriteU8(dst, adjRange->enaRange.startStep);
            sbufWriteU8(dst, adjRange->enaRange.endStep);
            sbufWriteU8(dst, adjRange->adjChannel);
            sbufWriteU8(dst, adjRange->adjRange1.startStep);
            sbufWriteU8(dst, adjRange->adjRange1.endStep);
            sbufWriteU8(dst, adjRange->adjRange2.startStep);
            sbufWriteU8(dst, adjRange->adjRange2.endStep);
            sbufWriteU16(dst, adjRange->adjMin);
            sbufWriteU16(dst, adjRange->adjMax);
            sbufWriteU8(dst, adjRange->adjStep);
        }
        break;

    case MSP_GET_ADJUSTMENT_FUNCTION_IDS:
        for (int i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
            const adjustmentRange_t *adjRange = adjustmentRanges(i);
            sbufWriteU8(dst, adjRange->function);
        }
        break;

    case MSP_MOTOR_CONFIG:
        sbufWriteU16(dst, motorConfig()->minthrottle);
        sbufWriteU16(dst, motorConfig()->maxthrottle);
        sbufWriteU16(dst, motorConfig()->mincommand);

        sbufWriteU8(dst, getMotorCount()); // compat: BLHeliSuite
        sbufWriteU8(dst, motorConfig()->motorPoleCount[0]); // compat: BLHeliSuite

#ifdef USE_DSHOT_TELEMETRY
        sbufWriteU8(dst, motorConfig()->dev.useDshotTelemetry);
#else
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, motorConfig()->dev.motorPwmProtocol);
        sbufWriteU16(dst, motorConfig()->dev.motorPwmRate);
        sbufWriteU8(dst, motorConfig()->dev.useUnsyncedPwm);

        for (int i = 0; i < 4; i++)
            sbufWriteU8(dst, motorConfig()->motorPoleCount[i]);
        for (int i = 0; i < 4; i++)
            sbufWriteU8(dst, motorConfig()->motorRpmLpf[i]);

        sbufWriteU16(dst, motorConfig()->mainRotorGearRatio[0]);
        sbufWriteU16(dst, motorConfig()->mainRotorGearRatio[1]);
        sbufWriteU16(dst, motorConfig()->tailRotorGearRatio[0]);
        sbufWriteU16(dst, motorConfig()->tailRotorGearRatio[1]);
        break;

#ifdef USE_GPS
    case MSP_GPS_CONFIG:
        sbufWriteU8(dst, gpsConfig()->provider);
        sbufWriteU8(dst, gpsConfig()->sbasMode);
        sbufWriteU8(dst, gpsConfig()->autoConfig);
        sbufWriteU8(dst, gpsConfig()->autoBaud);
        // Added in API version 1.43
        sbufWriteU8(dst, gpsConfig()->gps_set_home_point_once);
        sbufWriteU8(dst, gpsConfig()->gps_ublox_use_galileo);
        break;

    case MSP_RAW_GPS:
        sbufWriteU8(dst, STATE(GPS_FIX));
        sbufWriteU8(dst, gpsSol.numSat);
        sbufWriteU32(dst, gpsSol.llh.lat);
        sbufWriteU32(dst, gpsSol.llh.lon);
        sbufWriteU16(dst, (uint16_t)constrain(gpsSol.llh.altCm / 100, 0, UINT16_MAX)); // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. To maintain backwards compatibility compensate to 1m per lsb in MSP again.
        sbufWriteU16(dst, gpsSol.groundSpeed);
        sbufWriteU16(dst, gpsSol.groundCourse);
        // Added in API version 1.44
        sbufWriteU16(dst, gpsSol.hdop);
        break;

    case MSP_COMP_GPS:
        sbufWriteU16(dst, GPS_distanceToHome);
        sbufWriteU16(dst, GPS_directionToHome);
        sbufWriteU8(dst, GPS_update & 1);
        break;

    case MSP_GPSSVINFO:
        sbufWriteU8(dst, GPS_numCh);
       for (int i = 0; i < GPS_numCh; i++) {
           sbufWriteU8(dst, GPS_svinfo_chn[i]);
           sbufWriteU8(dst, GPS_svinfo_svid[i]);
           sbufWriteU8(dst, GPS_svinfo_quality[i]);
           sbufWriteU8(dst, GPS_svinfo_cno[i]);
       }
        break;

#ifdef USE_GPS_RESCUE
    case MSP_GPS_RESCUE:
        sbufWriteU16(dst, gpsRescueConfig()->angle);
        sbufWriteU16(dst, gpsRescueConfig()->initialAltitudeM);
        sbufWriteU16(dst, gpsRescueConfig()->descentDistanceM);
        sbufWriteU16(dst, gpsRescueConfig()->rescueGroundspeed);
        sbufWriteU16(dst, gpsRescueConfig()->throttleMin);
        sbufWriteU16(dst, gpsRescueConfig()->throttleMax);
        sbufWriteU16(dst, gpsRescueConfig()->throttleHover);
        sbufWriteU8(dst,  gpsRescueConfig()->sanityChecks);
        sbufWriteU8(dst,  gpsRescueConfig()->minSats);
        // Added in API version 1.43
        sbufWriteU16(dst, gpsRescueConfig()->ascendRate);
        sbufWriteU16(dst, gpsRescueConfig()->descendRate);
        sbufWriteU8(dst, gpsRescueConfig()->allowArmingWithoutFix);
        sbufWriteU8(dst, gpsRescueConfig()->altitudeMode);
        // Added in API version 1.44
        sbufWriteU16(dst, gpsRescueConfig()->minRescueDth);
        break;

    case MSP_GPS_RESCUE_PIDS:
        sbufWriteU16(dst, gpsRescueConfig()->throttleP);
        sbufWriteU16(dst, gpsRescueConfig()->throttleI);
        sbufWriteU16(dst, gpsRescueConfig()->throttleD);
        sbufWriteU16(dst, gpsRescueConfig()->velP);
        sbufWriteU16(dst, gpsRescueConfig()->velI);
        sbufWriteU16(dst, gpsRescueConfig()->velD);
        sbufWriteU16(dst, gpsRescueConfig()->yawP);
        break;
#endif
#endif

#if defined(USE_ACC)
    case MSP_ACC_TRIM:
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.pitch);
        sbufWriteU16(dst, accelerometerConfig()->accelerometerTrims.values.roll);

        break;
#endif
    case MSP_MIXER_CONFIG:
        sbufWriteU8(dst, mixerConfig()->main_rotor_dir);
        sbufWriteU8(dst, mixerConfig()->tail_rotor_mode);
        sbufWriteU8(dst, mixerConfig()->tail_motor_idle);
        sbufWriteU16(dst, mixerConfig()->tail_center_trim);
        sbufWriteU8(dst, mixerConfig()->swash_type);
        sbufWriteU8(dst, mixerConfig()->swash_ring);
        sbufWriteU16(dst, mixerConfig()->swash_phase);
        sbufWriteU16(dst, mixerConfig()->swash_pitch_limit);
        sbufWriteU16(dst, mixerConfig()->swash_trim[0]);
        sbufWriteU16(dst, mixerConfig()->swash_trim[1]);
        sbufWriteU16(dst, mixerConfig()->swash_trim[2]);
        sbufWriteU8(dst, mixerConfig()->swash_tta_precomp);
        sbufWriteU8(dst, mixerConfig()->swash_geo_correction);
        sbufWriteS8(dst, mixerConfig()->collective_tilt_correction_pos);
        sbufWriteS8(dst, mixerConfig()->collective_tilt_correction_neg);
        sbufWriteU8(dst, mixerConfig()->tail_motor_lead);
        break;

    case MSP_MIXER_INPUTS:
        for (int i = 0; i < MIXER_INPUT_COUNT; i++) {
          sbufWriteU16(dst, mixerInputs(i)->rate);
          sbufWriteU16(dst, mixerInputs(i)->min);
          sbufWriteU16(dst, mixerInputs(i)->max);
        }
        break;

    case MSP_MIXER_RULES:
        for (int i = 0; i < MIXER_RULE_COUNT; i++) {
          sbufWriteU8(dst, mixerRules(i)->oper);
          sbufWriteU8(dst, mixerRules(i)->input);
          sbufWriteU8(dst, mixerRules(i)->output);
          sbufWriteU16(dst, mixerRules(i)->offset);
          sbufWriteU16(dst, mixerRules(i)->weight);
        }
        break;

    case MSP_MIXER_OVERRIDE:
        for (int i = 0; i < MIXER_INPUT_COUNT; i++) {
            sbufWriteU16(dst, mixerGetOverride(i));
        }
        break;

    case MSP_RX_CONFIG:
        sbufWriteU8(dst, rxConfig()->serialrx_provider);
        sbufWriteU8(dst, rxConfig()->serialrx_inverted);
        sbufWriteU8(dst, rxConfig()->halfDuplex);
        sbufWriteU16(dst, rxConfig()->rx_pulse_min);
        sbufWriteU16(dst, rxConfig()->rx_pulse_max);
#ifdef USE_RX_SPI
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_protocol);
        sbufWriteU32(dst, rxSpiConfig()->rx_spi_id);
        sbufWriteU8(dst, rxSpiConfig()->rx_spi_rf_channel_count);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        sbufWriteU8(dst, rxConfig()->pinSwap);
        break;

    case MSP_FAILSAFE_CONFIG:
        sbufWriteU8(dst, failsafeConfig()->failsafe_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_off_delay);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle);
        sbufWriteU8(dst, failsafeConfig()->failsafe_switch_mode);
        sbufWriteU16(dst, failsafeConfig()->failsafe_throttle_low_delay);
        sbufWriteU8(dst, failsafeConfig()->failsafe_procedure);
        break;

    case MSP_RXFAIL_CONFIG:
        for (int i = 0; i < activeRcChannelCount; i++) {
            sbufWriteU8(dst, rxFailsafeChannelConfigs(i)->mode);
            sbufWriteU16(dst, RXFAIL_STEP_TO_CHANNEL_VALUE(rxFailsafeChannelConfigs(i)->step));
        }
        break;

    case MSP_RSSI_CONFIG:
        sbufWriteU8(dst, rxConfig()->rssi_channel);
        sbufWriteU8(dst, rxConfig()->rssi_scale);
        sbufWriteU8(dst, rxConfig()->rssi_invert);
        sbufWriteU8(dst, rxConfig()->rssi_offset);
        break;

    case MSP_RX_MAP:
        sbufWriteData(dst, rxConfig()->rcmap, RX_MAPPABLE_CHANNEL_COUNT);
        break;

    case MSP_RC_CONFIG:
        sbufWriteU16(dst, rcControlsConfig()->rc_center);
        sbufWriteU16(dst, rcControlsConfig()->rc_deflection);
        sbufWriteU16(dst, 0); // rcControlsConfig()->rc_arm_throttle
        sbufWriteU16(dst, rcControlsConfig()->rc_min_throttle);
        sbufWriteU16(dst, rcControlsConfig()->rc_max_throttle);
        sbufWriteU8(dst, rcControlsConfig()->rc_deadband);
        sbufWriteU8(dst, rcControlsConfig()->rc_yaw_deadband);
        break;

    case MSP_TELEMETRY_CONFIG:
        sbufWriteU8(dst, telemetryConfig()->telemetry_inverted);
        sbufWriteU8(dst, telemetryConfig()->halfDuplex);
        sbufWriteU32(dst, 0); // was telemetryConfig()->enableSensors
        sbufWriteU8(dst, telemetryConfig()->pinSwap);
        sbufWriteU8(dst, telemetryConfig()->crsf_telemetry_mode);
        sbufWriteU16(dst, telemetryConfig()->crsf_telemetry_link_rate);
        sbufWriteU16(dst, telemetryConfig()->crsf_telemetry_link_ratio);
        for (int i = 0; i < TELEM_SENSOR_SLOT_COUNT; i++) {
            sbufWriteU8(dst, telemetryConfig()->telemetry_sensors[i]);
        }
        break;

    case MSP_SERIAL_CONFIG:
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            if (serialIsPortAvailable(serialConfig()->portConfigs[i].identifier)) {
                sbufWriteU8(dst, serialConfig()->portConfigs[i].identifier);
                sbufWriteU32(dst, serialConfig()->portConfigs[i].functionMask);
                sbufWriteU8(dst, serialConfig()->portConfigs[i].msp_baudrateIndex);
                sbufWriteU8(dst, serialConfig()->portConfigs[i].gps_baudrateIndex);
                sbufWriteU8(dst, serialConfig()->portConfigs[i].telemetry_baudrateIndex);
                sbufWriteU8(dst, serialConfig()->portConfigs[i].blackbox_baudrateIndex);
            }
        }
        break;

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
            const hsvColor_t *color = &ledStripStatusModeConfig()->colors[i];
            sbufWriteU16(dst, color->h);
            sbufWriteU8(dst, color->s);
            sbufWriteU8(dst, color->v);
        }
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_LED_STRIP_CONFIG:
        for (int i = 0; i < LED_MAX_STRIP_LENGTH; i++) {
#ifdef USE_LED_STRIP_STATUS_MODE
            const ledConfig_t *ledConfig = &ledStripStatusModeConfig()->ledConfigs[i];
            sbufWriteU64(dst, *ledConfig);
#else
            sbufWriteU64(dst, 0);
#endif
        }

        // API 1.41 - add indicator for advanced profile support and the current profile selection
        // 0 = basic ledstrip available
        // 1 = advanced ledstrip available
#ifdef USE_LED_STRIP_STATUS_MODE
        sbufWriteU8(dst, 1);   // advanced ledstrip available
#else
        sbufWriteU8(dst, 0);   // only simple ledstrip available
#endif
        sbufWriteU8(dst, ledStripConfig()->ledstrip_profile);
        break;
#endif

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_LED_STRIP_MODECOLOR:
        for (int i = 0; i < LED_MODE_COUNT; i++) {
            for (int j = 0; j < LED_DIRECTION_COUNT; j++) {
                sbufWriteU8(dst, i);
                sbufWriteU8(dst, j);
                sbufWriteU8(dst, ledStripStatusModeConfig()->modeColors[i].color[j]);
            }
        }

        for (int j = 0; j < LED_SPECIAL_COLOR_COUNT; j++) {
            sbufWriteU8(dst, LED_MODE_COUNT);
            sbufWriteU8(dst, j);
            sbufWriteU8(dst, ledStripStatusModeConfig()->specialColors.color[j]);
        }

        sbufWriteU8(dst, LED_AUX_CHANNEL);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, ledStripStatusModeConfig()->ledstrip_aux_channel);
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_LED_STRIP_SETTINGS:
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_beacon_armed_only);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_beacon_color);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_beacon_percent);
        sbufWriteU16(dst, ledStripConfigMutable()->ledstrip_beacon_period_ms);
        sbufWriteU16(dst, ledStripConfigMutable()->ledstrip_blink_period_ms);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_brightness);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_fade_rate);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_flicker_rate);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_grb_rgb);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_profile);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_race_color);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_visual_beeper);
        sbufWriteU8(dst, ledStripConfigMutable()->ledstrip_visual_beeper_color);
        break;
#endif

#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)
    case MSP_BUS_SERVO_CONFIG:
        for (int i = 0; i < BUS_SERVO_CHANNELS; i++) {
            sbufWriteU8(dst, busServoConfigMutable()->sourceType[i]);
        }
        break;
#endif

    case MSP_DATAFLASH_SUMMARY:
        serializeDataflashSummaryReply(dst);
        break;

    case MSP_BLACKBOX_CONFIG:
#ifdef USE_BLACKBOX
        sbufWriteU8(dst, 1); // Blackbox supported
        sbufWriteU8(dst, blackboxConfig()->device);
        sbufWriteU8(dst, blackboxConfig()->mode);
        sbufWriteU16(dst, blackboxConfig()->denom);
        sbufWriteU32(dst, blackboxConfig()->fields);
        sbufWriteU16(dst, blackboxConfig()->initialEraseFreeSpaceKiB);
        sbufWriteU8(dst, blackboxConfig()->rollingErase);
        sbufWriteU8(dst, blackboxConfig()->gracePeriod);
#else
        sbufWriteU8(dst, 0); // Blackbox not supported
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU32(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        break;

    case MSP_SDCARD_SUMMARY:
        serializeSDCardSummaryReply(dst);
        break;

    case MSP_SENSOR_ALIGNMENT:
#ifdef USE_MULTI_GYRO
        sbufWriteU8(dst, gyroDeviceConfig(0)->alignment);
        sbufWriteU8(dst, gyroDeviceConfig(1)->alignment);
#else
        sbufWriteU8(dst, gyroDeviceConfig(0)->alignment);
        sbufWriteU8(dst, ALIGN_DEFAULT);
#endif
#if defined(USE_MAG)
        sbufWriteU8(dst, compassConfig()->mag_alignment);
#else
        sbufWriteU8(dst, 0);
#endif
        break;

    case MSP_ADVANCED_CONFIG:
        sbufWriteU8(dst, 1); // compat: gyro denom
        sbufWriteU8(dst, pidConfig()->pid_process_denom);
        sbufWriteU8(dst, motorConfig()->dev.useUnsyncedPwm);
        sbufWriteU8(dst, motorConfig()->dev.motorPwmProtocol);
        sbufWriteU16(dst, motorConfig()->dev.motorPwmRate);
        break;

    case MSP_FILTER_CONFIG:
        sbufWriteU8(dst, gyroConfig()->gyro_hardware_lpf);
        sbufWriteU8(dst, gyroConfig()->gyro_lpf1_type);
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_static_hz);
        sbufWriteU8(dst, gyroConfig()->gyro_lpf2_type);
        sbufWriteU16(dst, gyroConfig()->gyro_lpf2_static_hz);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_1);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_1);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_hz_2);
        sbufWriteU16(dst, gyroConfig()->gyro_soft_notch_cutoff_2);
#if defined(USE_DYN_LPF)
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_dyn_min_hz);
        sbufWriteU16(dst, gyroConfig()->gyro_lpf1_dyn_max_hz);
#else
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
#if defined(USE_DYN_NOTCH_FILTER)
        sbufWriteU8(dst, dynNotchConfig()->dyn_notch_count);
        sbufWriteU8(dst, dynNotchConfig()->dyn_notch_q);
        sbufWriteU16(dst, dynNotchConfig()->dyn_notch_min_hz);
        sbufWriteU16(dst, dynNotchConfig()->dyn_notch_max_hz);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
        sbufWriteU16(dst, 0);
        sbufWriteU16(dst, 0);
#endif
#if defined(USE_RPM_FILTER)
        sbufWriteU8(dst, rpmFilterConfig()->preset);
        sbufWriteU8(dst, rpmFilterConfig()->min_hz);
#else
        sbufWriteU8(dst, 0);
        sbufWriteU8(dst, 0);
#endif
        break;

    case MSP_PID_PROFILE:
        sbufWriteU8(dst, currentPidProfile->pid_mode);
        sbufWriteU8(dst, currentPidProfile->error_decay_time_ground);
        sbufWriteU8(dst, currentPidProfile->error_decay_time_cyclic);
        sbufWriteU8(dst, currentPidProfile->error_decay_time_yaw);
        sbufWriteU8(dst, currentPidProfile->error_decay_limit_cyclic);
        sbufWriteU8(dst, currentPidProfile->error_decay_limit_yaw);
        sbufWriteU8(dst, 1); // was currentPidProfile->error_rotation
        sbufWriteU8(dst, currentPidProfile->error_limit[0]);
        sbufWriteU8(dst, currentPidProfile->error_limit[1]);
        sbufWriteU8(dst, currentPidProfile->error_limit[2]);
        sbufWriteU8(dst, currentPidProfile->gyro_cutoff[0]);
        sbufWriteU8(dst, currentPidProfile->gyro_cutoff[1]);
        sbufWriteU8(dst, currentPidProfile->gyro_cutoff[2]);
        sbufWriteU8(dst, currentPidProfile->dterm_cutoff[0]);
        sbufWriteU8(dst, currentPidProfile->dterm_cutoff[1]);
        sbufWriteU8(dst, currentPidProfile->dterm_cutoff[2]);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_type);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff[0]);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff[1]);
        sbufWriteU8(dst, currentPidProfile->iterm_relax_cutoff[2]);
        sbufWriteU8(dst, currentPidProfile->yaw_cw_stop_gain);
        sbufWriteU8(dst, currentPidProfile->yaw_ccw_stop_gain);
        sbufWriteU8(dst, currentPidProfile->yaw_precomp_cutoff);
        sbufWriteU8(dst, currentPidProfile->yaw_cyclic_ff_gain);
        sbufWriteU8(dst, currentPidProfile->yaw_collective_ff_gain);
        sbufWriteU8(dst, 0); // was currentPidProfile->yaw_collective_dynamic_gain
        sbufWriteU8(dst, 0); // was currentPidProfile->yaw_collective_dynamic_decay
        sbufWriteU8(dst, currentPidProfile->pitch_collective_ff_gain);
        /* Angle mode */
        sbufWriteU8(dst, currentPidProfile->angle.level_strength);
        sbufWriteU8(dst, currentPidProfile->angle.level_limit);
        /* Horizon mode */
        sbufWriteU8(dst, currentPidProfile->horizon.level_strength);
        /* Acro trainer */
        sbufWriteU8(dst, currentPidProfile->trainer.gain);
        sbufWriteU8(dst, currentPidProfile->trainer.angle_limit);
        /* Cyclic cross coupling */
        sbufWriteU8(dst, currentPidProfile->cyclic_cross_coupling_gain);
        sbufWriteU8(dst, currentPidProfile->cyclic_cross_coupling_ratio);
        sbufWriteU8(dst, currentPidProfile->cyclic_cross_coupling_cutoff);
        /* Offset limits */
        sbufWriteU8(dst, currentPidProfile->offset_limit[0]);
        sbufWriteU8(dst, currentPidProfile->offset_limit[1]);
        /* B-term cutoffs */
        sbufWriteU8(dst, currentPidProfile->bterm_cutoff[0]);
        sbufWriteU8(dst, currentPidProfile->bterm_cutoff[1]);
        sbufWriteU8(dst, currentPidProfile->bterm_cutoff[2]);
        /* Inertia precomps */
        sbufWriteU8(dst, currentPidProfile->yaw_inertia_precomp_gain);
        sbufWriteU8(dst, currentPidProfile->yaw_inertia_precomp_cutoff);
        /* Error decay gain cyclic */
        sbufWriteU8(dst, currentPidProfile->error_decay_gain_cyclic);
        /* Master gains */
        sbufWriteU8(dst, currentPidProfile->cyclic_master_gain);
        sbufWriteU8(dst, currentPidProfile->yaw_master_gain);
        break;

    case MSP_RESCUE_PROFILE:
        sbufWriteU8(dst, currentPidProfile->rescue.mode);
        sbufWriteU8(dst, currentPidProfile->rescue.flip_mode);
        sbufWriteU8(dst, currentPidProfile->rescue.flip_gain);
        sbufWriteU8(dst, currentPidProfile->rescue.level_gain);
        sbufWriteU8(dst, currentPidProfile->rescue.pull_up_time);
        sbufWriteU8(dst, currentPidProfile->rescue.climb_time);
        sbufWriteU8(dst, currentPidProfile->rescue.flip_time);
        sbufWriteU8(dst, currentPidProfile->rescue.exit_time);
        sbufWriteU16(dst, currentPidProfile->rescue.pull_up_collective);
        sbufWriteU16(dst, currentPidProfile->rescue.climb_collective);
        sbufWriteU16(dst, currentPidProfile->rescue.hover_collective);
        sbufWriteU16(dst, currentPidProfile->rescue.hover_altitude);
        sbufWriteU16(dst, currentPidProfile->rescue.alt_p_gain);
        sbufWriteU16(dst, currentPidProfile->rescue.alt_i_gain);
        sbufWriteU16(dst, currentPidProfile->rescue.alt_d_gain);
        sbufWriteU16(dst, currentPidProfile->rescue.max_collective);
        sbufWriteU16(dst, currentPidProfile->rescue.max_setpoint_rate);
        sbufWriteU16(dst, currentPidProfile->rescue.max_setpoint_accel);
        break;

    case MSP_GOVERNOR_PROFILE:
        sbufWriteU16(dst, currentPidProfile->governor.headspeed);
        sbufWriteU8(dst, currentPidProfile->governor.gain);
        sbufWriteU8(dst, currentPidProfile->governor.p_gain);
        sbufWriteU8(dst, currentPidProfile->governor.i_gain);
        sbufWriteU8(dst, currentPidProfile->governor.d_gain);
        sbufWriteU8(dst, currentPidProfile->governor.f_gain);
        sbufWriteU8(dst, currentPidProfile->governor.tta_gain);
        sbufWriteU8(dst, currentPidProfile->governor.tta_limit);
        sbufWriteU8(dst, currentPidProfile->governor.yaw_weight);
        sbufWriteU8(dst, currentPidProfile->governor.cyclic_weight);
        sbufWriteU8(dst, currentPidProfile->governor.collective_weight);
        sbufWriteU8(dst, currentPidProfile->governor.max_throttle);
        sbufWriteU8(dst, currentPidProfile->governor.min_throttle);
        sbufWriteU8(dst, currentPidProfile->governor.fallback_drop);
        sbufWriteU16(dst, currentPidProfile->governor.flags);
        sbufWriteU8(dst, currentPidProfile->governor.tta_threshold);
        sbufWriteU8(dst, currentPidProfile->governor.tta_bank_limit);
        sbufWriteU8(dst, currentPidProfile->governor.tta_bank_rate);
        sbufWriteU8(dst, currentPidProfile->governor.tta_bank_release);
        break;

    case MSP_SENSOR_CONFIG:
#if defined(USE_ACC)
        sbufWriteU8(dst, accelerometerConfig()->acc_hardware);
#else
        sbufWriteU8(dst, 0);
#endif
#ifdef USE_BARO
        sbufWriteU8(dst, barometerConfig()->baro_hardware);
#else
        sbufWriteU8(dst, BARO_NONE);
#endif
#ifdef USE_MAG
        sbufWriteU8(dst, compassConfig()->mag_hardware);
#else
        sbufWriteU8(dst, MAG_NONE);
#endif
        sbufWriteU8(dst, gyroConfig()->gyro_to_use);
        sbufWriteU8(dst, gyroConfig()->gyro_high_fsr);
        sbufWriteU8(dst, gyroConfig()->gyroMovementCalibrationThreshold);
        sbufWriteU16(dst, gyroConfig()->gyroCalibrationDuration);
        sbufWriteU16(dst, 0); // gyroConfig()->gyro_offset_yaw
        sbufWriteU8(dst, gyroConfig()->checkOverflow);
        break;

#if defined(USE_VTX_COMMON)
    case MSP_VTX_CONFIG:
        {
            const vtxDevice_t *vtxDevice = vtxCommonDevice();
            unsigned vtxStatus = 0;
            vtxDevType_e vtxType = VTXDEV_UNKNOWN;
            uint8_t deviceIsReady = 0;
            if (vtxDevice) {
                vtxCommonGetStatus(vtxDevice, &vtxStatus);
                vtxType = vtxCommonGetDeviceType(vtxDevice);
                deviceIsReady = vtxCommonDeviceIsReady(vtxDevice) ? 1 : 0;
            }
            sbufWriteU8(dst, vtxType);
            sbufWriteU8(dst, vtxSettingsConfig()->band);
            sbufWriteU8(dst, vtxSettingsConfig()->channel);
            sbufWriteU8(dst, vtxSettingsConfig()->power);
            sbufWriteU8(dst, (vtxStatus & VTX_STATUS_PIT_MODE) ? 1 : 0);
            sbufWriteU16(dst, vtxSettingsConfig()->freq);
            sbufWriteU8(dst, deviceIsReady);
            sbufWriteU8(dst, vtxSettingsConfig()->lowPowerDisarm);

            // API version 1.42
            sbufWriteU16(dst, vtxSettingsConfig()->pitModeFreq);
#ifdef USE_VTX_TABLE
            sbufWriteU8(dst, 1);   // vtxtable is available
            sbufWriteU8(dst, vtxTableConfig()->bands);
            sbufWriteU8(dst, vtxTableConfig()->channels);
            sbufWriteU8(dst, vtxTableConfig()->powerLevels);
#else
            sbufWriteU8(dst, 0);
            sbufWriteU8(dst, 0);
            sbufWriteU8(dst, 0);
            sbufWriteU8(dst, 0);
#endif

        }
        break;
#endif

    case MSP_TX_INFO:
        sbufWriteU8(dst, rssiSource);
        uint8_t rtcDateTimeIsSet = 0;
#ifdef USE_RTC_TIME
        dateTime_t dt;
        if (rtcGetDateTime(&dt)) {
            rtcDateTimeIsSet = 1;
        }
#else
        rtcDateTimeIsSet = RTC_NOT_SUPPORTED;
#endif
        sbufWriteU8(dst, rtcDateTimeIsSet);

        break;
#ifdef USE_RTC_TIME
    case MSP_RTC:
        {
            dateTime_t dt;
            if (rtcGetDateTime(&dt)) {
                sbufWriteU16(dst, dt.year);
                sbufWriteU8(dst, dt.month);
                sbufWriteU8(dst, dt.day);
                sbufWriteU8(dst, dt.hours);
                sbufWriteU8(dst, dt.minutes);
                sbufWriteU8(dst, dt.seconds);
                sbufWriteU16(dst, dt.millis);
            }
        }

        break;
#endif

    case MSP_GOVERNOR_CONFIG:
        sbufWriteU8(dst, governorConfig()->gov_mode);
        sbufWriteU16(dst, governorConfig()->gov_startup_time);
        sbufWriteU16(dst, governorConfig()->gov_spoolup_time);
        sbufWriteU16(dst, governorConfig()->gov_tracking_time);
        sbufWriteU16(dst, governorConfig()->gov_recovery_time);
        sbufWriteU16(dst, governorConfig()->gov_throttle_hold_timeout);
        sbufWriteU16(dst, 0); // governorConfig()->gov_lost_headspeed_timeout
        sbufWriteU16(dst, governorConfig()->gov_autorotation_timeout);
        sbufWriteU16(dst, 0); // governorConfig()->gov_autorotation_bailout_time
        sbufWriteU16(dst, 0); // governorConfig()->gov_autorotation_min_entry_time
        sbufWriteU8(dst, governorConfig()->gov_handover_throttle);
        sbufWriteU8(dst, governorConfig()->gov_pwr_filter);
        sbufWriteU8(dst, governorConfig()->gov_rpm_filter);
        sbufWriteU8(dst, governorConfig()->gov_tta_filter);
        sbufWriteU8(dst, governorConfig()->gov_ff_filter);
        sbufWriteU8(dst, 0); // governorConfig()->gov_spoolup_min_throttle
        sbufWriteU8(dst, governorConfig()->gov_d_filter);
        sbufWriteU16(dst, governorConfig()->gov_spooldown_time);
        sbufWriteU8(dst, governorConfig()->gov_throttle_type);
        sbufWriteS8(dst, 0);
        sbufWriteS8(dst, 0);
        sbufWriteU8(dst, governorConfig()->gov_idle_throttle);
        sbufWriteU8(dst, governorConfig()->gov_auto_throttle);
        for (int i=0; i<GOV_THROTTLE_CURVE_POINTS; i++)
            sbufWriteU8(dst, governorConfig()->gov_bypass_throttle[i]);
        break;

#ifdef USE_FBUS_MASTER
    case MSP_XACT_SERVO_LIST:
        // List every XACT servo discovered since the last MSP_SET_XACT_SCAN. The firmware
        // reads every discovered servo's parameters in the background (not just whichever one
        // gets selected -- see fbusXactTrackServo()/xactAdvanceReadField() in fbus_xact.c), so
        // Channel is usually already available here without the GUI needing to select a servo
        // first.
        // Response format: count, then count * (phyID, appIdOffset, conflict, duplicateAppId,
        //                  ready, channel)
        // appIdOffset/channel read as 0 until ready is 1 -- see
        // fbusXactRequestParamsRead()/fbusXactIsServoParamsReady() in fbus_xact.h.
        // conflict is 1 if this Physical ID has answered with more than one App ID, meaning
        // two servos most likely share it and are colliding on the bus (see fbus_xact.h).
        // duplicateAppId is 1 if another discovered servo (a different Physical ID) shares
        // this one's App ID -- writes to either are refused until this is resolved, see
        // fbusXactHasDuplicateAppId() in fbus_xact.h.
        {
            const uint8_t count = fbusMasterIsEnabled() ? fbusXactGetDiscoveredServoCount() : 0;
            sbufWriteU8(dst, count);
            for (uint8_t i = 0; i < count; i++) {
                const uint8_t phyID = fbusXactGetDiscoveredServoPhyID(i);
                xactServoParams_t params;
                memset(&params, 0, sizeof(params));
                fbusXactGetServoParams(phyID, &params);
                sbufWriteU8(dst, phyID);
                sbufWriteU8(dst, params.appIdOffset);
                sbufWriteU8(dst, fbusXactHasServoConflict(phyID) ? 1 : 0);
                sbufWriteU8(dst, fbusXactHasDuplicateAppId(phyID) ? 1 : 0);
                sbufWriteU8(dst, fbusXactIsServoParamsReady(phyID) ? 1 : 0);
                sbufWriteU8(dst, params.channel);
            }
        }

        break;
#endif

    default:
        unsupportedCommand = true;
    }
    return !unsupportedCommand;
}

void mspGetOptionalIndex(sbuf_t *src, const range_t *range, int *value)
{
    if (sbufBytesRemaining(src) > 0) {
        *value = constrain(sbufReadU8(src), range->min, range->max);
    }
}

void mspGetOptionalIndexRange(sbuf_t *src, const range_t *range, range_t *value)
{
    if (sbufBytesRemaining(src) > 0) {
        value->min = value->max = constrain(sbufReadU8(src), range->min, range->max);
        if (sbufBytesRemaining(src) > 0) {
            value->max = constrain(sbufReadU8(src), value->min, range->max);
        }
    }
}

static mspResult_e mspFcProcessOutCommandWithArg(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src, sbuf_t *dst, mspPostProcessFnPtr *mspPostProcessFn)
{
    switch (cmdMSP) {
#ifdef USE_ESC_SENSOR
    case MSP2_ESC_SENSOR_TRIAL:
        // action: 0 = poll only, 1 = (re)start a scan, 2 = stop/cancel. No
        // `inverted` field here (ESC telemetry never inverts) - just
        // halfDuplex/pinSwap.
        if (sbufBytesRemaining(src) >= 1) {
            const uint8_t action = sbufReadU8(src);
            if (action == 1) {
                escSensorTrialStart();
            } else if (action == 2) {
                escSensorTrialStop();
            }
        }

        {
            const escSensorTrialStatus_t status = escSensorTrialGetStatus();
            sbufWriteU8(dst, status.state);
            sbufWriteU8(dst, status.comboIndex);
            sbufWriteU8(dst, status.halfDuplex);
            sbufWriteU8(dst, status.pinSwap);
            sbufWriteU16(dst, status.elapsedMs);
            // Bench-diagnostic fields, temporary - appended (not inserted)
            // so the wire format stays backward compatible with the
            // original 6-byte response.
            sbufWriteU16(dst, status.frameDelta);
            sbufWriteU8(dst, status.comboCount);
            sbufWriteU8(dst, status.portOpen);
        }
        break;
#endif

#ifdef USE_SERIAL_RX
    case MSP2_RX_SERIAL_TRIAL:
        // action: 0 = poll only, 1 = (re)start a scan, 2 = stop/cancel - always
        // restores the pre-trial wiring and reports the resulting status
        // either way. Cycles serialrx_inverted/halfDuplex/pinSwap live for
        // the already-configured serialrx_provider and reports which combo
        // (if any) produces signal.
        if (sbufBytesRemaining(src) >= 1) {
            const uint8_t action = sbufReadU8(src);
            if (action == 1) {
                rxSerialTrialStart();
            } else if (action == 2) {
                rxSerialTrialStop();
            }
        }

        {
            const rxSerialTrialStatus_t status = rxSerialTrialGetStatus();
            sbufWriteU8(dst, status.state);
            sbufWriteU8(dst, status.comboIndex);
            sbufWriteU8(dst, status.inverted);
            sbufWriteU8(dst, status.halfDuplex);
            sbufWriteU8(dst, status.pinSwap);
            sbufWriteU16(dst, status.elapsedMs);
        }
        break;
#endif

#if defined(USE_SERVOS) && defined(USE_MOTOR)
    case MSP2_TAIL_MOTOR_OUTPUT:
        {
            tailOutputResult_e result = TAIL_OUTPUT_OK;

            if (sbufBytesRemaining(src) >= 1) {
                const uint8_t action = sbufReadU8(src);
                if (action == 1) {
                    result = setTailOutput(TAIL_OUTPUT_SERVO);
                } else if (action == 2) {
                    result = setTailOutput(TAIL_OUTPUT_MOTOR);
                } else if (action != 0) {
                    result = TAIL_OUTPUT_ERR_INVALID;
                }
            }

            sbufWriteU8(dst, getTailOutput());
            sbufWriteU8(dst, result);
        }
        break;
#endif

#ifdef USE_ACC
    case MSP2_BOARD_AUTO_ALIGN:
        if (sbufBytesRemaining(src) >= 1) {
            const uint8_t action = sbufReadU8(src);
            if (action == 1) {
                boardAutoAlignStart();
            }
        }

        {
            const boardAutoAlignStatus_t status = boardAutoAlignGetStatus();
            sbufWriteU8(dst, status.state);
            sbufWriteS16(dst, status.rollDegrees);
            sbufWriteS16(dst, status.pitchDegrees);
            sbufWriteS16(dst, status.yawDegrees);
            sbufWriteU8(dst, status.matchedSamples);
        }
        break;
#endif

#ifdef USE_RPM_FILTER
    case MSP_RPM_FILTER_V2:
        if (sbufBytesRemaining(src) == 1) {
            const uint axis = sbufReadU8(src);
            if (axis >= RPM_FILTER_AXIS_COUNT)
                return MSP_RESULT_ERROR;
            for (uint bank = 0; bank < RPM_FILTER_NOTCH_COUNT; bank++) {
                sbufWriteU8(dst, rpmFilterConfig()->custom.notch_source[axis][bank]);
                sbufWriteU16(dst, rpmFilterConfig()->custom.notch_center[axis][bank]);
                sbufWriteU8(dst, rpmFilterConfig()->custom.notch_q[axis][bank]);
            }
        }
        else {
            return MSP_RESULT_ERROR;
        }
        break;
#endif

    case MSP_BOXNAMES:
        {
            const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            serializeBoxReply(dst, page, &serializeBoxNameFn);
        }
        break;
    case MSP_BOXIDS:
        {
            const int page = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            serializeBoxReply(dst, page, &serializeBoxPermanentIdFn);
        }
        break;
#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)
    case MSP_GET_BUS_SERVO_CONFIG:
        {
            const int rem = sbufBytesRemaining(src);
            if (rem != 1) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t index = sbufReadU8(src);
            if (index >= BUS_SERVO_CHANNELS) {
                return MSP_RESULT_ERROR;
            }

            sbufWriteU8(dst, busServoConfigMutable()->sourceType[index]);
        }
        break;
#endif
#ifdef USE_TUNE_ADVISOR
    case MSP2_GET_TUNE_ADVISOR: {
        // One axis per request (U8 axis: 0 roll, 1 pitch, 2 yaw). Payload version 3 packs each
        // value into as few bytes as the client needs: 51 bytes, the most one CRSF frame carries:
        // a frame holds 58 bytes and the MSP header takes 6, but sendMspReply() sends a reply
        // that exactly fills one as two frames, the second only a status byte (msp_shared.c).
        // 12 S.Port/FBUS frames instead of 16. A field added later takes it past one CRSF frame.
        // Counts saturate at 65535 (about 11 min of 100 Hz samples); bigRebounds (no advice reads
        // it; the Ethos suite clears it after each flight) and scaled values saturate at their
        // byte's range.
        // Axis 3 asks for the profiles and settings the statistics were measured on, which an
        // axis reply has no room for: after a profile switch they are not the active ones.
        if (sbufBytesRemaining(src) != 1) {
            return MSP_RESULT_ERROR;
        }
        const uint8_t axis = sbufReadU8(src);
        if (axis > XYZ_AXIS_COUNT) {
            return MSP_RESULT_ERROR;
        }

        tuneAdvisorTune_t tune;
        if (!tuneAdvisorGetTune(&tune)) {
            tuneAdvisorReadTune(&tune);
        }

        sbufWriteU8(dst, 3); // payload version
        // bits 0-1 axis, bit 2 collecting now, bits 3-5 rates type
        sbufWriteU8(dst, axis | (tuneAdvisorIsCollecting() ? 0x04 : 0) | ((tune.ratesType & 0x07) << 3));
        sbufWriteU16(dst, mspSatU16(tuneAdvisorGetValidSamples() / TA_SAMPLE_HZ));

        if (axis == XYZ_AXIS_COUNT) {
            sbufWriteU8(dst, tune.pidProfile + 1);
            sbufWriteU8(dst, tune.rateProfile + 1);
            sbufWriteU8(dst, tune.cyclicPolar);
            sbufWriteU8(dst, tune.cyclicRing);
            sbufWriteU8(dst, tune.relaxType);
            break;
        }

        tuneAdvisorAxis_t ta;
        tuneAdvisorGetAxis(axis, &ta);

        // The tune these numbers belong to, so a client can suggest new values
        sbufWriteU32(dst, mspPackGains(tune.P[axis], tune.F[axis], tune.B[axis]));
        sbufWriteU8(dst, tune.relaxCutoff[axis]);
        sbufWriteU8(dst, tune.rcRate[axis]);
        sbufWriteU8(dst, tune.sRate[axis]);

        sbufWriteU16(dst, mspSatU16(ta.ffCount));
        sbufWriteU8(dst, mspScaledU8(ta.ffGain, 64));               // x64, 0..3.98
        sbufWriteU8(dst, mspScaledS8(ta.ffCorr, 100));              // x100, -1..1
        sbufWriteU8(dst, MIN(ta.ffLagMs, UINT8_MAX));               // ms, 0..250
        for (int i = 0; i < TA_SP_BAND_COUNT; i++) {
            sbufWriteU8(dst, mspScaledU8(ta.spBand[i].gain, 64));
            sbufWriteU16(dst, mspSatU16(ta.spBand[i].count));
        }
        for (int i = 0; i < TA_COLL_BAND_COUNT; i++) {
            sbufWriteU8(dst, mspScaledU8(ta.collBand[i].gain, 64));
            sbufWriteU16(dst, mspSatU16(ta.collBand[i].count));
        }

        sbufWriteU16(dst, mspSatU16(ta.fullCount));
        sbufWriteU16(dst, mspSatU16(ta.fullSatCount));
        sbufWriteU8(dst, mspScaledU8(ta.fullRatio, 100));           // x100, 0..2.55
        sbufWriteU8(dst, mspScaledU8(ta.fullMaxRate, 0.1f));        // 10 deg/s steps, 0..2550

        sbufWriteU16(dst, ta.releases);
        sbufWriteU8(dst, MIN(ta.bigRebounds, UINT8_MAX));
        sbufWriteU8(dst, mspScaledU8(ta.meanRebound, 100));         // x100, 0..2.55
        sbufWriteU8(dst, mspScaledU8(ta.meanOvershoot, 64));        // x64, 0..3.98
        sbufWriteU8(dst, mspScaledU8(ta.meanCounter, 100));         // x100, 0..2.55
        sbufWriteU16(dst, mspRatio(ta.meanIterm));                  // x1000, signed: needs the range and the 0.01s

        sbufWriteU16(dst, mspSatU16(ta.shakeCount));
        sbufWriteU8(dst, mspScaledU8(ta.shakeRms, 4));              // x4, 0..63.75 deg/s
        break;
    }
#endif

    case MSP_GET_MIXER_INPUT:
        {
            const int rem = sbufBytesRemaining(src);
            if (rem != 1) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t i = sbufReadU8(src);
            if (i >= MIXER_INPUT_COUNT) {
                return MSP_RESULT_ERROR;
            }

            sbufWriteU16(dst, mixerInputs(i)->rate);
            sbufWriteU16(dst, mixerInputs(i)->min);
            sbufWriteU16(dst, mixerInputs(i)->max);
        }
        break;
#ifdef USE_SERVOS
    case MSP_SET_SERVO_CONFIG:
        {
            const int rem = sbufBytesRemaining(src);
            // Expect index (U8) + eight U16 fields = 1 + 8*2 bytes
            if (rem != 1 + 8 * 2) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t i = sbufReadU8(src);
            if (i >= MAX_SUPPORTED_SERVOS) {
                return MSP_RESULT_ERROR;
            }

            // Read and apply new servo parameters in the same order as GET
            servoParamsMutable(i)->mid   = sbufReadU16(src);
            servoParamsMutable(i)->min   = sbufReadU16(src);
            servoParamsMutable(i)->max   = sbufReadU16(src);
            servoParamsMutable(i)->rneg  = sbufReadU16(src);
            servoParamsMutable(i)->rpos  = sbufReadU16(src);
            servoParamsMutable(i)->rate  = sbufReadU16(src);
            servoParamsMutable(i)->speed = sbufReadU16(src);
            servoParamsMutable(i)->flags = sbufReadU16(src);

            // Validate and fix the servo configuration
            validateAndFixServoConfig();
        }
        break;
    case MSP_GET_SERVO_CONFIG:
        {
            const int rem = sbufBytesRemaining(src);
            if (rem != 1) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t i = sbufReadU8(src);
            if (i >= MAX_SUPPORTED_SERVOS) {
                return MSP_RESULT_ERROR;
            }

            sbufWriteU16(dst, servoParams(i)->mid);
            sbufWriteU16(dst, servoParams(i)->min);
            sbufWriteU16(dst, servoParams(i)->max);
            sbufWriteU16(dst, servoParams(i)->rneg);
            sbufWriteU16(dst, servoParams(i)->rpos);
            sbufWriteU16(dst, servoParams(i)->rate);
            sbufWriteU16(dst, servoParams(i)->speed);
            sbufWriteU16(dst, servoParams(i)->flags);
        }
        break;
#endif
    case MSP_GET_ADJUSTMENT_RANGE:
        {
            const int rem = sbufBytesRemaining(src);
            if (rem != 1) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t i = sbufReadU8(src);

            if (i >= MAX_ADJUSTMENT_RANGE_COUNT) {
                return MSP_RESULT_ERROR;
            }

            // Serialize EXACTLY one entry using the same field order/encoding
            // as the legacy MSP_ADJUSTMENT_RANGES response.
            const adjustmentRange_t *adjRange = adjustmentRanges(i);

            sbufWriteU8(dst, adjRange->function);
            sbufWriteU8(dst, adjRange->enaChannel);
            sbufWriteU8(dst, adjRange->enaRange.startStep);
            sbufWriteU8(dst, adjRange->enaRange.endStep);
            sbufWriteU8(dst, adjRange->adjChannel);
            sbufWriteU8(dst, adjRange->adjRange1.startStep);
            sbufWriteU8(dst, adjRange->adjRange1.endStep);
            sbufWriteU8(dst, adjRange->adjRange2.startStep);
            sbufWriteU8(dst, adjRange->adjRange2.endStep);
            sbufWriteU16(dst, adjRange->adjMin);
            sbufWriteU16(dst, adjRange->adjMax);
            sbufWriteU8(dst, adjRange->adjStep);
        }
        break;        
    case MSP_REBOOT:
        if (ARMING_FLAG(ARMED)) {
            return MSP_RESULT_ERROR;
        }

        if (sbufBytesRemaining(src)) {
            rebootMode = sbufReadU8(src);

            if (rebootMode >= MSP_REBOOT_COUNT
#if !defined(USE_USB_MSC)
                || rebootMode == MSP_REBOOT_MSC || rebootMode == MSP_REBOOT_MSC_UTC
#endif
                ) {
                return MSP_RESULT_ERROR;
            }
        } else {
            rebootMode = MSP_REBOOT_FIRMWARE;
        }

        sbufWriteU8(dst, rebootMode);

#if defined(USE_USB_MSC)
        if (rebootMode == MSP_REBOOT_MSC) {
            if (mscCheckFilesystemReady()) {
                sbufWriteU8(dst, 1);
            } else {
                sbufWriteU8(dst, 0);

                return MSP_RESULT_ACK;
            }
        }
#endif

#if defined(USE_MSP_OVER_TELEMETRY)
        if (featureIsEnabled(FEATURE_RX_SPI) && srcDesc == getMspTelemetryDescriptor()) {
            dispatchAdd(&mspRebootEntry, MSP_DISPATCH_DELAY_US);
        } else
#endif
        if (mspPostProcessFn) {
            *mspPostProcessFn = mspRebootFn;
        }

        break;
    case MSP_MULTIPLE_MSP:
        {
            uint8_t maxMSPs = 0;
            if (sbufBytesRemaining(src) == 0) {
                return MSP_RESULT_ERROR;
            }
            int bytesRemaining = sbufBytesRemaining(dst) - 1; // need to keep one byte for checksum
            mspPacket_t packetIn, packetOut;
            sbufInit(&packetIn.buf, src->end, src->end);
            uint8_t* resetInputPtr = src->ptr;
            while (sbufBytesRemaining(src) && bytesRemaining > 0) {
                uint8_t newMSP = sbufReadU8(src);
                sbufInit(&packetOut.buf, dst->ptr, dst->end);
                packetIn.cmd = newMSP;
                mspFcProcessCommand(srcDesc, &packetIn, &packetOut, NULL);
                uint8_t mspSize = sbufPtr(&packetOut.buf) - dst->ptr;
                mspSize++; // need to add length information for each MSP
                bytesRemaining -= mspSize;
                if (bytesRemaining >= 0) {
                    maxMSPs++;
                }
            }
            src->ptr = resetInputPtr;
            sbufInit(&packetOut.buf, dst->ptr, dst->end);
            for (int i = 0; i < maxMSPs; i++) {
                uint8_t* sizePtr = sbufPtr(&packetOut.buf);
                sbufWriteU8(&packetOut.buf, 0); // dummy
                packetIn.cmd = sbufReadU8(src);
                mspFcProcessCommand(srcDesc, &packetIn, &packetOut, NULL);
                (*sizePtr) = sbufPtr(&packetOut.buf) - (sizePtr + 1);
            }
            dst->ptr = packetOut.buf.ptr;
        }
        break;

#ifdef USE_VTX_TABLE
    case MSP_VTXTABLE_BAND:
        {
            const uint8_t band = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            if (band > 0 && band <= VTX_TABLE_MAX_BANDS) {
                sbufWriteU8(dst, band);  // band number (same as request)
                sbufWriteU8(dst, VTX_TABLE_BAND_NAME_LENGTH); // band name length
                for (int i = 0; i < VTX_TABLE_BAND_NAME_LENGTH; i++) { // band name bytes
                    sbufWriteU8(dst, vtxTableConfig()->bandNames[band - 1][i]);
                }
                sbufWriteU8(dst, vtxTableConfig()->bandLetters[band - 1]); // band letter
                sbufWriteU8(dst, vtxTableConfig()->isFactoryBand[band - 1]); // CUSTOM = 0; FACTORY = 1
                sbufWriteU8(dst, vtxTableConfig()->channels); // number of channel frequencies to follow
                for (int i = 0; i < vtxTableConfig()->channels; i++) { // the frequency for each channel
                    sbufWriteU16(dst, vtxTableConfig()->frequency[band - 1][i]);
                }
            } else {
                return MSP_RESULT_ERROR;
            }
        }
        break;

    case MSP_VTXTABLE_POWERLEVEL:
        {
            const uint8_t powerLevel = sbufBytesRemaining(src) ? sbufReadU8(src) : 0;
            if (powerLevel > 0 && powerLevel <= VTX_TABLE_MAX_POWER_LEVELS) {
                sbufWriteU8(dst, powerLevel);  // powerLevel number (same as request)
                sbufWriteU16(dst, vtxTableConfig()->powerValues[powerLevel - 1]);
                sbufWriteU8(dst, VTX_TABLE_POWER_LABEL_LENGTH); // powerLevel label length
                for (int i = 0; i < VTX_TABLE_POWER_LABEL_LENGTH; i++) { // powerlevel label bytes
                    sbufWriteU8(dst, vtxTableConfig()->powerLabels[powerLevel - 1][i]);
                }
            } else {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif // USE_VTX_TABLE

    case MSP_RESET_CONF:
        {
#if defined(USE_CUSTOM_DEFAULTS)
            defaultsType_e defaultsType = DEFAULTS_TYPE_CUSTOM;
#endif
            if (sbufBytesRemaining(src) >= 1) {
                // Added in MSP API 1.42
#if defined(USE_CUSTOM_DEFAULTS)
                defaultsType = sbufReadU8(src);
#else
                sbufReadU8(src);
#endif
            }

            bool success = false;
            if (!ARMING_FLAG(ARMED)) {
#if defined(USE_CUSTOM_DEFAULTS)
                success = resetEEPROM(defaultsType == DEFAULTS_TYPE_CUSTOM);
#else
                success = resetEEPROM(false);
#endif

                if (success && mspPostProcessFn) {
                    rebootMode = MSP_REBOOT_FIRMWARE;
                    *mspPostProcessFn = mspRebootFn;
                }
            }

            // Added in API version 1.42
            sbufWriteU8(dst, success);
        }

        break;

#ifdef USE_FBUS_MASTER
    case MSP_XACT_PARAMS:
        // GET all parameters of one discovered XACT servo, selected by physical ID -- pick
        // one from MSP_XACT_SERVO_LIST first. Kicks off a fresh read for it if none has
        // completed yet, so the caller should keep polling this until "ready" comes back 1.
        // A read with an unanswered field stays not ready and is retried by the next request.
        // Field set mirrors FrSky's own "XAct" ETHOS Device Config Lua script.
        // Request format: phyID
        // Response format: ready, conflict, duplicateAppId, phyID, appIdOffset, firmwareVersion,
        //                  dataRate, range, direction, pulseType, channel, center(signed),
        //                  holdingStrength, operationSmoothing, deadband, hasExtendedParams,
        //                  workingMode, maxAngle
        // duplicateAppId is 1 if another discovered servo shares this one's App ID -- see
        // fbusXactHasDuplicateAppId() in fbus_xact.h. Saving is refused while this is true,
        // unless the save is itself changing App ID to something now-unique.
        {
            xactServoParams_t params;
            memset(&params, 0, sizeof(params));
            bool ready = false;
            bool conflict = false;
            bool duplicateAppId = false;

            if (fbusMasterIsEnabled() && sbufBytesRemaining(src) >= 1) {
                const uint8_t phyID = sbufReadU8(src);
                if (fbusXactGetServoParams(phyID, &params)) {
                    ready = fbusXactIsServoParamsReady(phyID);
                    conflict = fbusXactHasServoConflict(phyID);
                    duplicateAppId = fbusXactHasDuplicateAppId(phyID);
                    if (!ready) {
                        fbusXactRequestParamsRead(phyID);
                    }
                }
            }

            sbufWriteU8(dst, ready ? 1 : 0);
            sbufWriteU8(dst, conflict ? 1 : 0);
            sbufWriteU8(dst, duplicateAppId ? 1 : 0);
            sbufWriteU8(dst, params.physicalId);          // 0x00
            sbufWriteU8(dst, params.appIdOffset);         // 0x01
            sbufWriteU8(dst, params.firmwareVersion);     // 0xFE, read-only
            sbufWriteU16(dst, params.dataRate);           // 0x02
            sbufWriteU8(dst, params.range);               // 0x04
            sbufWriteU8(dst, params.direction);           // 0x05
            sbufWriteU8(dst, params.pulseType);           // 0x06
            sbufWriteU8(dst, params.channel);             // 0x07
            sbufWriteU8(dst, (uint8_t)params.center);     // 0x08, signed -125..125
            sbufWriteU8(dst, params.holdingStrength);     // 0x11
            sbufWriteU8(dst, params.operationSmoothing);  // 0x13
            sbufWriteU8(dst, params.deadband);            // 0x21
            sbufWriteU8(dst, params.hasExtendedParams ? 1 : 0);
            sbufWriteU8(dst, params.workingMode);         // 0x40, only if hasExtendedParams
            sbufWriteU16(dst, params.maxAngle);           // 0x41, only if hasExtendedParams
        }
        break;
#endif
    default:
        return MSP_RESULT_CMD_UNKNOWN;
    }
    return MSP_RESULT_ACK;
}

#ifdef USE_FLASHFS
static void mspFcDataFlashReadCommand(sbuf_t *dst, sbuf_t *src)
{
    const unsigned int dataSize = sbufBytesRemaining(src);
    const uint32_t readAddress = sbufReadU32(src);
    uint16_t readLength;
    bool allowCompression = false;
    bool useLegacyFormat;
    if (dataSize >= sizeof(uint32_t) + sizeof(uint16_t)) {
        readLength = sbufReadU16(src);
        if (sbufBytesRemaining(src)) {
            allowCompression = sbufReadU8(src);
        }
        useLegacyFormat = false;
    } else {
        readLength = 128;
        useLegacyFormat = true;
    }

    serializeDataflashReadReply(dst, readAddress, readLength, useLegacyFormat, allowCompression);
}
#endif

static mspResult_e mspProcessInCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src)
{
    uint32_t i;
    uint8_t value;
    const unsigned int dataSize = sbufBytesRemaining(src);
    switch (cmdMSP) {
    case MSP_SELECT_SETTING:
        value = sbufReadU8(src);
        if ((value & RATEPROFILE_MASK) == 0) {
            if (value >= PID_PROFILE_COUNT) {
                value = 0;
            }
            changePidProfile(value);
        } else {
            value = value & ~RATEPROFILE_MASK;

            if (value >= CONTROL_RATE_PROFILE_COUNT) {
                value = 0;
            }
            changeControlRateProfile(value);
        }
        break;

    case MSP_COPY_PROFILE:
        if (dataSize < 3) {
            return MSP_RESULT_ERROR;
        }
        value = sbufReadU8(src);        // 0 = pid profile, 1 = control rate profile
        uint8_t dstProfileIndex = sbufReadU8(src);
        uint8_t srcProfileIndex = sbufReadU8(src);
        if (value == 0) {
            if (!pidCopyProfile(dstProfileIndex, srcProfileIndex)) {
                return MSP_RESULT_ERROR;
            }
            tuneAdvisorTuneChanged();
            if (!ARMING_FLAG(ARMED) && dstProfileIndex == getCurrentPidProfileIndex()) {
                changePidProfile(dstProfileIndex);
            }
        }
        else if (value == 1) {
            if (!copyControlRateProfile(dstProfileIndex, srcProfileIndex)) {
                return MSP_RESULT_ERROR;
            }
            tuneAdvisorTuneChanged();
            if (!ARMING_FLAG(ARMED) && dstProfileIndex == getCurrentControlRateProfileIndex()) {
              changeControlRateProfile(dstProfileIndex);
            }
        }
        else {
            return MSP_RESULT_ERROR;
        }
        break;

#if defined(USE_GPS) || defined(USE_MAG)
    case MSP_SET_HEADING:
        magHold = sbufReadU16(src);
        break;
#endif

    case MSP_SET_RAW_RC:
#ifdef USE_RX_MSP
        {
            uint8_t channelCount = dataSize / sizeof(uint16_t);
            if (channelCount > MAX_SUPPORTED_RC_CHANNEL_COUNT) {
                return MSP_RESULT_ERROR;
            } else {
                uint16_t frame[MAX_SUPPORTED_RC_CHANNEL_COUNT];
                for (int i = 0; i < channelCount; i++) {
                    frame[i] = sbufReadU16(src);
                }
                rxMspFrameReceive(frame, channelCount);
            }
        }
#endif
        break;
#if defined(USE_ACC)
    case MSP_SET_ACC_TRIM:
        accelerometerConfigMutable()->accelerometerTrims.values.pitch = sbufReadU16(src);
        accelerometerConfigMutable()->accelerometerTrims.values.roll  = sbufReadU16(src);

        break;
#endif

    case MSP_SET_DEBUG_CONFIG:
        systemConfigMutable()->debug_mode = sbufReadU8(src);
        systemConfigMutable()->debug_axis = sbufReadU8(src);
        break;

    case MSP_SET_ARMING_CONFIG:
        armingConfigMutable()->auto_disarm_delay = sbufReadU8(src);
        break;

    case MSP_SET_PID_TUNING:
        for (int i = 0; i < PID_AXIS_COUNT; i++) {
            currentPidProfile->pid[i].P = sbufReadU16(src);
            currentPidProfile->pid[i].I = sbufReadU16(src);
            currentPidProfile->pid[i].D = sbufReadU16(src);
            currentPidProfile->pid[i].F = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 6) {
            for (int i = 0; i < PID_AXIS_COUNT; i++) {
                currentPidProfile->pid[i].B = sbufReadU16(src);
            }
        }
        if (sbufBytesRemaining(src) >= 4) {
            for (int i = 0; i < CYCLIC_AXIS_COUNT; i++) {
                currentPidProfile->pid[i].O = sbufReadU16(src);
            }
        }
        pidLoadProfile(currentPidProfile);
        tuneAdvisorTuneChanged();
        break;

    case MSP_SET_MODE_RANGE:
        i = sbufReadU8(src);
        if (i < MAX_MODE_ACTIVATION_CONDITION_COUNT) {
            modeActivationCondition_t *mac = modeActivationConditionsMutable(i);
            i = sbufReadU8(src);
            const box_t *box = findBoxByPermanentId(i);
            if (box) {
                mac->modeId = box->boxId;
                mac->auxChannelIndex = sbufReadU8(src);
                mac->range.startStep = sbufReadU8(src);
                mac->range.endStep = sbufReadU8(src);
                if (sbufBytesRemaining(src) != 0) {
                    mac->modeLogic = sbufReadU8(src);

                    i = sbufReadU8(src);
                    mac->linkedTo = findBoxByPermanentId(i)->boxId;
                }
                rcControlsInit();
            } else {
                return MSP_RESULT_ERROR;
            }
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_ADJUSTMENT_RANGE:
        i = sbufReadU8(src);
        if (i < MAX_ADJUSTMENT_RANGE_COUNT) {
            adjustmentRange_t *adjRange = adjustmentRangesMutable(i);
            adjRange->function = sbufReadU8(src);
            adjRange->enaChannel = sbufReadU8(src);
            adjRange->enaRange.startStep = sbufReadU8(src);
            adjRange->enaRange.endStep = sbufReadU8(src);
            adjRange->adjChannel = sbufReadU8(src);
            adjRange->adjRange1.startStep = sbufReadU8(src);
            adjRange->adjRange1.endStep = sbufReadU8(src);
            adjRange->adjRange2.startStep = sbufReadU8(src);
            adjRange->adjRange2.endStep = sbufReadU8(src);
            adjRange->adjMin = sbufReadU16(src);
            adjRange->adjMax = sbufReadU16(src);
            adjRange->adjStep = sbufReadU8(src);
            adjustmentRangeReset(i);
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_RC_TUNING:
        currentControlRateProfile->rates_type = sbufReadU8(src);
        for (int i = 0; i < 4; i++) {
            currentControlRateProfile->rcRates[i] = sbufReadU8(src);
            currentControlRateProfile->rcExpo[i] = sbufReadU8(src);
            currentControlRateProfile->sRates[i] = sbufReadU8(src);
            currentControlRateProfile->response_time[i] = sbufReadU8(src);
            currentControlRateProfile->accel_limit[i] = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 8) {
            for (int i = 0; i < 4; i++) {
                currentControlRateProfile->setpoint_boost_gain[i] =
                    sbufReadU8(src);
                currentControlRateProfile->setpoint_boost_cutoff[i] =
                    sbufReadU8(src);
            }
        }
        if (sbufBytesRemaining(src) >= 3) {
            currentControlRateProfile->yaw_dynamic_ceiling_gain = sbufReadU8(src);
            currentControlRateProfile->yaw_dynamic_deadband_gain = sbufReadU8(src);
            currentControlRateProfile->yaw_dynamic_deadband_filter= sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 1) {
            currentControlRateProfile->cyclic_ring = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 1) {
            currentControlRateProfile->cyclic_polar = sbufReadU8(src);
        }
        loadControlRateProfile();
        tuneAdvisorTuneChanged();
        break;

#ifdef USE_MSP_SET_MOTOR
    case MSP_SET_MOTOR:
#ifdef USE_MOTOR
        for (int i = 0; i < getMotorCount(); i++) {
            int throttle = sbufReadU16(src);
            if (motorIsEnabled() && motorIsMotorEnabled(i)) {
                if (throttle >= 1000 && throttle <= 2000)
                    setMotorOverride(i, throttle - 1000, 0);
            }
        }
#endif
        break;
#endif

    case MSP_SET_MOTOR_OVERRIDE:
#ifdef USE_MOTOR
        i = sbufReadU8(src);
        if (i >= MAX_SUPPORTED_MOTORS) {
            return MSP_RESULT_ERROR;
        }
        setMotorOverride(i, sbufReadU16(src), MOTOR_OVERRIDE_TIMEOUT);
#endif
        break;

    case MSP_SET_MOTOR_CONFIG:
        motorConfigMutable()->minthrottle = sbufReadU16(src);
        motorConfigMutable()->maxthrottle = sbufReadU16(src);
        motorConfigMutable()->mincommand = sbufReadU16(src);

        // sbufReadU8(src); MSP_MOTOR_CONFIG has motorCount here
        sbufReadU8(src); // compat: motorPoleCount

#if defined(USE_DSHOT_TELEMETRY)
        motorConfigMutable()->dev.useDshotTelemetry = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        motorConfigMutable()->dev.motorPwmProtocol = sbufReadU8(src);
        motorConfigMutable()->dev.motorPwmRate = sbufReadU16(src);
        motorConfigMutable()->dev.useUnsyncedPwm = sbufReadU8(src);

        for (int i = 0; i < 4; i++)
            motorConfigMutable()->motorPoleCount[i] = sbufReadU8(src);
        for (int i = 0; i < 4; i++)
            motorConfigMutable()->motorRpmLpf[i] = sbufReadU8(src);

        motorConfigMutable()->mainRotorGearRatio[0] = sbufReadU16(src);
        motorConfigMutable()->mainRotorGearRatio[1] = sbufReadU16(src);
        motorConfigMutable()->tailRotorGearRatio[0] = sbufReadU16(src);
        motorConfigMutable()->tailRotorGearRatio[1] = sbufReadU16(src);
        break;

#ifdef USE_GPS
    case MSP_SET_GPS_CONFIG:
        gpsConfigMutable()->provider = sbufReadU8(src);
        gpsConfigMutable()->sbasMode = sbufReadU8(src);
        gpsConfigMutable()->autoConfig = sbufReadU8(src);
        gpsConfigMutable()->autoBaud = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 2) {
            // Added in API version 1.43
            gpsConfigMutable()->gps_set_home_point_once = sbufReadU8(src);
            gpsConfigMutable()->gps_ublox_use_galileo = sbufReadU8(src);
        }
        break;

#ifdef USE_GPS_RESCUE
        case MSP_SET_GPS_RESCUE:
        gpsRescueConfigMutable()->angle = sbufReadU16(src);
        gpsRescueConfigMutable()->initialAltitudeM = sbufReadU16(src);
        gpsRescueConfigMutable()->descentDistanceM = sbufReadU16(src);
        gpsRescueConfigMutable()->rescueGroundspeed = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleMin = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleMax = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleHover = sbufReadU16(src);
        gpsRescueConfigMutable()->sanityChecks = sbufReadU8(src);
        gpsRescueConfigMutable()->minSats = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 6) {
            // Added in API version 1.43
            gpsRescueConfigMutable()->ascendRate = sbufReadU16(src);
            gpsRescueConfigMutable()->descendRate = sbufReadU16(src);
            gpsRescueConfigMutable()->allowArmingWithoutFix = sbufReadU8(src);
            gpsRescueConfigMutable()->altitudeMode = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 2) {
            // Added in API version 1.44
            gpsRescueConfigMutable()->minRescueDth = sbufReadU16(src);
        }
        break;

    case MSP_SET_GPS_RESCUE_PIDS:
        gpsRescueConfigMutable()->throttleP = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleI = sbufReadU16(src);
        gpsRescueConfigMutable()->throttleD = sbufReadU16(src);
        gpsRescueConfigMutable()->velP = sbufReadU16(src);
        gpsRescueConfigMutable()->velI = sbufReadU16(src);
        gpsRescueConfigMutable()->velD = sbufReadU16(src);
        gpsRescueConfigMutable()->yawP = sbufReadU16(src);
        break;
#endif
#endif

#ifdef USE_SERVOS
    case MSP_SET_SERVO_CONFIGURATION:
        if (dataSize != 1 + 16) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        
        // Check if bus servos are actually configured
        if (hasBusServosConfigured()) {
            // When bus servos are configured, map the received index to actual servo index
            // Skip unconfigured PWM servos between getServoCount() and BUS_SERVO_OFFSET
            const uint8_t pwmServoCount = getServoCount();
            const uint8_t totalCount = pwmServoCount + BUS_SERVO_CHANNELS;
            
            if (i >= totalCount) {
                return MSP_RESULT_ERROR;
            }
            
            // Map received index to actual servo index
            if (i < pwmServoCount) {
                // Configured PWM servo (S1-Sn where n = getServoCount())
                // Index stays the same (0 to pwmServoCount-1)
            } else {
                // Bus servo (S9-S26)
                // Map from sequential index to bus servo index
                i = BUS_SERVO_OFFSET + (i - pwmServoCount);
            }
        } else {
            // When bus servos are not configured, only accept PWM servo indices
            if (i >= getServoCount()) {
                return MSP_RESULT_ERROR;
            }
        }
        
        if (i >= MAX_SUPPORTED_SERVOS) {
            return MSP_RESULT_ERROR;
        }
        
        servoParamsMutable(i)->mid = sbufReadU16(src);
        servoParamsMutable(i)->min = sbufReadU16(src);
        servoParamsMutable(i)->max = sbufReadU16(src);
        servoParamsMutable(i)->rneg = sbufReadU16(src);
        servoParamsMutable(i)->rpos = sbufReadU16(src);
        servoParamsMutable(i)->rate = sbufReadU16(src);
        servoParamsMutable(i)->speed = sbufReadU16(src);
        servoParamsMutable(i)->flags = sbufReadU16(src);
        
        // Validate and fix the servo configuration
        validateAndFixServoConfig();
        break;

    case MSP_SET_SERVO_OVERRIDE:
        // payload: U8 idx + U16 value, optional U16 timeout ms (the
        // override lapses unless re-sent). Any other length is refused, so
        // a stray byte can't turn a timed override into a persistent one.
        if (dataSize != 3 && dataSize != 5) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        if (i >= MAX_SUPPORTED_SERVOS) {
            return MSP_RESULT_ERROR;
        }
        {
            const int16_t value = sbufReadU16(src);
            if (dataSize == 5) {
                setServoOverrideTimed(i, value, sbufReadU16(src));
            } else {
                setServoOverride(i, value);
            }
        }
        break;

    case MSP_SET_SERVO_OVERRIDE_ALL: {
        // payload: U16 value (e.g. 0 => enable/center-focus, 2001 => disable),
        // optional U16 timeout ms
        if (dataSize != 2 && dataSize != 4) {
            return MSP_RESULT_ERROR;
        }
        const int16_t v = sbufReadU16(src);
        // A supplied timeout is always timed, 0 included: the setter clamps
        // it to OVERRIDE_TIMEOUT_MIN_MS. Only the 2-byte payload is
        // persistent.
        const bool timed = (dataSize == 4);
        const uint16_t timeoutMs = timed ? sbufReadU16(src) : 0;
        for (int s = 0; s < MAX_SUPPORTED_SERVOS; s++) {
            if (timed) {
                setServoOverrideTimed(s, v, timeoutMs);
            } else {
                setServoOverride(s, v);
            }
        }
        break;
    }

    case MSP_SET_SERVO_CENTER:
        // payload: U8 idx + U16 mid  => 3 bytes
        if (dataSize != 1 + 2) {
            return MSP_RESULT_ERROR;
        }

        i = sbufReadU8(src);
        if (i >= MAX_SUPPORTED_SERVOS) {
            return MSP_RESULT_ERROR;
        }

        servoParamsMutable(i)->mid = sbufReadU16(src);
        
        // Validate and fix the servo configuration
        validateAndFixServoConfig();
        break;


#endif

    case MSP_SET_RESET_CURR_PID:
        resetPidProfile(currentPidProfile);
        tuneAdvisorTuneChanged();
        break;

    case MSP_SET_SENSOR_ALIGNMENT:
        gyroDeviceConfigMutable(0)->alignment = sbufReadU8(src);
        gyroDeviceConfigMutable(1)->alignment = sbufReadU8(src);
#if defined(USE_MAG)
        compassConfigMutable()->mag_alignment = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        break;

    case MSP_SET_ADVANCED_CONFIG:
        sbufReadU8(src);  // compat: gyro denom
        pidConfigMutable()->pid_process_denom = sbufReadU8(src);
        break;

    case MSP_SET_FILTER_CONFIG:
        gyroConfigMutable()->gyro_hardware_lpf = sbufReadU8(src);
        gyroConfigMutable()->gyro_lpf1_type = sbufReadU8(src);
        gyroConfigMutable()->gyro_lpf1_static_hz = sbufReadU16(src);
        gyroConfigMutable()->gyro_lpf2_type = sbufReadU8(src);
        gyroConfigMutable()->gyro_lpf2_static_hz = sbufReadU16(src);
        gyroConfigMutable()->gyro_soft_notch_hz_1 = sbufReadU16(src);
        gyroConfigMutable()->gyro_soft_notch_cutoff_1 = sbufReadU16(src);
        gyroConfigMutable()->gyro_soft_notch_hz_2 = sbufReadU16(src);
        gyroConfigMutable()->gyro_soft_notch_cutoff_2 = sbufReadU16(src);
#if defined(USE_DYN_LPF)
        gyroConfigMutable()->gyro_lpf1_dyn_min_hz = sbufReadU16(src);
        gyroConfigMutable()->gyro_lpf1_dyn_max_hz = sbufReadU16(src);
#else
        sbufReadU16(src);
        sbufReadU16(src);
#endif
#if defined(USE_DYN_NOTCH_FILTER)
        dynNotchConfigMutable()->dyn_notch_count = sbufReadU8(src);
        dynNotchConfigMutable()->dyn_notch_q = sbufReadU8(src);
        dynNotchConfigMutable()->dyn_notch_min_hz = sbufReadU16(src);
        dynNotchConfigMutable()->dyn_notch_max_hz = sbufReadU16(src);
#else
        sbufReadU8(src);
        sbufReadU8(src);
        sbufReadU16(src);
        sbufReadU16(src);
#endif
#if defined(USE_RPM_FILTER)
        if (sbufBytesRemaining(src) >= 2) {
            rpmFilterConfigMutable()->preset = sbufReadU8(src);
            rpmFilterConfigMutable()->min_hz = sbufReadU8(src);
        }
#endif
        // reinitialize the gyro filters with the new values
        validateAndFixGyroConfig();
        gyroInitFilters();
#if defined(USE_RPM_FILTER)
        validateAndFixRPMFilterConfig();
        rpmFilterInit();
#endif
        break;

#ifdef USE_RPM_FILTER
    case MSP_SET_RPM_FILTER_V2:
        if (sbufBytesRemaining(src) == 1 + 4 * RPM_FILTER_NOTCH_COUNT) {
            const uint axis = sbufReadU8(src);
            if (axis >= RPM_FILTER_AXIS_COUNT)
                return MSP_RESULT_ERROR;
            for (uint bank = 0; bank < RPM_FILTER_NOTCH_COUNT; bank++) {
                rpmFilterConfigMutable()->custom.notch_source[axis][bank] = sbufReadU8(src);
                rpmFilterConfigMutable()->custom.notch_center[axis][bank] = sbufReadU16(src);
                rpmFilterConfigMutable()->custom.notch_q[axis][bank] = sbufReadU8(src);
            }
            validateAndFixRPMFilterConfig();
            rpmFilterInit();
        }
        else {
            return MSP_RESULT_ERROR;
        }
        break;
#endif

    case MSP_SET_PID_PROFILE:
        currentPidProfile->pid_mode = sbufReadU8(src);
        currentPidProfile->error_decay_time_ground = sbufReadU8(src);
        currentPidProfile->error_decay_time_cyclic = sbufReadU8(src);
        currentPidProfile->error_decay_time_yaw = sbufReadU8(src);
        currentPidProfile->error_decay_limit_cyclic = sbufReadU8(src);
        currentPidProfile->error_decay_limit_yaw = sbufReadU8(src);
        sbufReadU8(src); // was currentPidProfile->error_rotation
        currentPidProfile->error_limit[0] = sbufReadU8(src);
        currentPidProfile->error_limit[1] = sbufReadU8(src);
        currentPidProfile->error_limit[2] = sbufReadU8(src);
        currentPidProfile->gyro_cutoff[0] = sbufReadU8(src);
        currentPidProfile->gyro_cutoff[1] = sbufReadU8(src);
        currentPidProfile->gyro_cutoff[2] = sbufReadU8(src);
        currentPidProfile->dterm_cutoff[0] = sbufReadU8(src);
        currentPidProfile->dterm_cutoff[1] = sbufReadU8(src);
        currentPidProfile->dterm_cutoff[2] = sbufReadU8(src);
        currentPidProfile->iterm_relax_type = sbufReadU8(src);
        currentPidProfile->iterm_relax_cutoff[0] = sbufReadU8(src);
        currentPidProfile->iterm_relax_cutoff[1] = sbufReadU8(src);
        currentPidProfile->iterm_relax_cutoff[2] = sbufReadU8(src);
        currentPidProfile->yaw_cw_stop_gain = sbufReadU8(src);
        currentPidProfile->yaw_ccw_stop_gain = sbufReadU8(src);
        currentPidProfile->yaw_precomp_cutoff = sbufReadU8(src);
        currentPidProfile->yaw_cyclic_ff_gain = sbufReadU8(src);
        currentPidProfile->yaw_collective_ff_gain = sbufReadU8(src);
        sbufReadU8(src); // was currentPidProfile->yaw_collective_dynamic_gain
        sbufReadU8(src); // was currentPidProfile->yaw_collective_dynamic_decay
        currentPidProfile->pitch_collective_ff_gain = sbufReadU8(src);
        /* Angle mode */
        currentPidProfile->angle.level_strength = sbufReadU8(src);
        currentPidProfile->angle.level_limit = sbufReadU8(src);
        /* Horizon mode */
        currentPidProfile->horizon.level_strength = sbufReadU8(src);
        /* Acro trainer */
        currentPidProfile->trainer.gain = sbufReadU8(src);
        currentPidProfile->trainer.angle_limit = sbufReadU8(src);
        /* Cyclic cross coupling */
        if (sbufBytesRemaining(src) >= 3) {
            currentPidProfile->cyclic_cross_coupling_gain = sbufReadU8(src);
            currentPidProfile->cyclic_cross_coupling_ratio = sbufReadU8(src);
            currentPidProfile->cyclic_cross_coupling_cutoff = sbufReadU8(src);
        }
        /* Offset limits */
        if (sbufBytesRemaining(src) >= 2) {
            currentPidProfile->offset_limit[0] = sbufReadU8(src);
            currentPidProfile->offset_limit[1] = sbufReadU8(src);
        }
        /* B-term cutoffs */
        if (sbufBytesRemaining(src) >= 3) {
            currentPidProfile->bterm_cutoff[0] = sbufReadU8(src);
            currentPidProfile->bterm_cutoff[1] = sbufReadU8(src);
            currentPidProfile->bterm_cutoff[2] = sbufReadU8(src);
        }
        /* Inertia precomps */
        if (sbufBytesRemaining(src) >= 2) {
            currentPidProfile->yaw_inertia_precomp_gain = sbufReadU8(src);
            currentPidProfile->yaw_inertia_precomp_cutoff = sbufReadU8(src);
        }
        /* Error decay gain cyclic */
        if (sbufBytesRemaining(src) >= 1) {
            currentPidProfile->error_decay_gain_cyclic = sbufReadU8(src);
        }
        /* Master gains */
        if (sbufBytesRemaining(src) >= 2) {
            currentPidProfile->cyclic_master_gain = constrain(sbufReadU8(src), MASTER_GAIN_MIN, MASTER_GAIN_MAX);
            currentPidProfile->yaw_master_gain = constrain(sbufReadU8(src), MASTER_GAIN_MIN, MASTER_GAIN_MAX);
        }
        /* Load new values */
        pidLoadProfile(currentPidProfile);
        tuneAdvisorTuneChanged();
        break;

    case MSP_SET_RESCUE_PROFILE:
        currentPidProfile->rescue.mode = sbufReadU8(src);
        currentPidProfile->rescue.flip_mode = sbufReadU8(src);
        currentPidProfile->rescue.flip_gain = sbufReadU8(src);
        currentPidProfile->rescue.level_gain = sbufReadU8(src);
        currentPidProfile->rescue.pull_up_time = sbufReadU8(src);
        currentPidProfile->rescue.climb_time = sbufReadU8(src);
        currentPidProfile->rescue.flip_time = sbufReadU8(src);
        currentPidProfile->rescue.exit_time = sbufReadU8(src);
        currentPidProfile->rescue.pull_up_collective = sbufReadU16(src);
        currentPidProfile->rescue.climb_collective = sbufReadU16(src);
        currentPidProfile->rescue.hover_collective = sbufReadU16(src);
        currentPidProfile->rescue.hover_altitude = sbufReadU16(src);
        currentPidProfile->rescue.alt_p_gain = sbufReadU16(src);
        currentPidProfile->rescue.alt_i_gain = sbufReadU16(src);
        currentPidProfile->rescue.alt_d_gain = sbufReadU16(src);
        currentPidProfile->rescue.max_collective = sbufReadU16(src);
        currentPidProfile->rescue.max_setpoint_rate = sbufReadU16(src);
        currentPidProfile->rescue.max_setpoint_accel = sbufReadU16(src);
        /* Load new values */
        rescueInitProfile(currentPidProfile);
        break;

    case MSP_SET_GOVERNOR_PROFILE:
        currentPidProfile->governor.headspeed = sbufReadU16(src);
        currentPidProfile->governor.gain = sbufReadU8(src);
        currentPidProfile->governor.p_gain = sbufReadU8(src);
        currentPidProfile->governor.i_gain = sbufReadU8(src);
        currentPidProfile->governor.d_gain = sbufReadU8(src);
        currentPidProfile->governor.f_gain = sbufReadU8(src);
        currentPidProfile->governor.tta_gain = sbufReadU8(src);
        currentPidProfile->governor.tta_limit = sbufReadU8(src);
        currentPidProfile->governor.yaw_weight = sbufReadU8(src);
        currentPidProfile->governor.cyclic_weight = sbufReadU8(src);
        currentPidProfile->governor.collective_weight = sbufReadU8(src);
        currentPidProfile->governor.max_throttle = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 1) {
            currentPidProfile->governor.min_throttle = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 3) {
            currentPidProfile->governor.fallback_drop = sbufReadU8(src);
            currentPidProfile->governor.flags = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 4) {
            currentPidProfile->governor.tta_threshold = constrain(sbufReadU8(src), 0, 250);
            currentPidProfile->governor.tta_bank_limit = constrain(sbufReadU8(src), 0, 25);
            currentPidProfile->governor.tta_bank_rate = constrain(sbufReadU8(src), 1, 100);
            currentPidProfile->governor.tta_bank_release = constrain(sbufReadU8(src), 10, 100);
        }
        /* Load new values */
        governorInitProfile(currentPidProfile);
        break;

    case MSP_SET_SENSOR_CONFIG:
#if defined(USE_ACC)
        accelerometerConfigMutable()->acc_hardware = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
#if defined(USE_BARO)
        barometerConfigMutable()->baro_hardware = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
#if defined(USE_MAG)
        compassConfigMutable()->mag_hardware = sbufReadU8(src);
#else
        sbufReadU8(src);
#endif
        gyroConfigMutable()->gyro_to_use = sbufReadU8(src);
        gyroConfigMutable()->gyro_high_fsr = sbufReadU8(src);
        gyroConfigMutable()->gyroMovementCalibrationThreshold = sbufReadU8(src);
        gyroConfigMutable()->gyroCalibrationDuration = sbufReadU16(src);
        sbufReadU16(src); // gyroConfigMutable()->gyro_offset_yaw
        gyroConfigMutable()->checkOverflow = sbufReadU8(src);
        validateAndFixGyroConfig();
        break;

#ifdef USE_ACC
    case MSP_ACC_CALIBRATION:
        if (!ARMING_FLAG(ARMED))
            accStartCalibration();
        break;
#endif

#if defined(USE_MAG)
    case MSP_MAG_CALIBRATION:
        if (!ARMING_FLAG(ARMED)) {
            compassStartCalibration();
        }
        break;
#endif

#ifdef USE_ESC_SENSOR
    case MSP_SET_ESC_SENSOR_CONFIG:
        escSensorConfigMutable()->protocol = sbufReadU8(src);
        escSensorConfigMutable()->halfDuplex = sbufReadU8(src);
        escSensorConfigMutable()->update_hz = sbufReadU16(src);
        escSensorConfigMutable()->current_offset = sbufReadU16(src);
        sbufReadU32(src); // Was HW4 parameters
        if (sbufBytesRemaining(src) >= 1) {
            escSensorConfigMutable()->pinSwap = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 3) {
            escSensorConfigMutable()->voltage_correction = sbufReadS8(src);
            escSensorConfigMutable()->current_correction = sbufReadS8(src);
            escSensorConfigMutable()->consumption_correction = sbufReadS8(src);
        }
        break;

    case MSP_SET_ESC_PARAMETERS:
        {
            const uint8_t len = escGetParamBufferLength();
            if (len == 0)
                return MSP_RESULT_ERROR;

            if (sbufBytesRemaining(src) < len)
                return MSP_RESULT_ERROR;

            sbufReadData(src, escGetParamUpdBuffer(), len);

            if (!escCommitParameters())
                return MSP_RESULT_ERROR;
        }
        break;
    
    case MSP_SET_4WIF_ESC_FWD_PROG:
        {
            if (ARMING_FLAG(ARMED)) {
                return MSP_RESULT_ERROR;
            }

            /* Expect exactly one byte: the ESC id */
            const int rem = sbufBytesRemaining(src);
            if (rem != 1) {
                return MSP_RESULT_ERROR;
            }

            uint8_t id = sbufReadU8(src);
            if (escSelect4WIfById(id) != 0) {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif

    case MSP_EEPROM_WRITE:
        if (ARMING_FLAG(ARMED)) {
            setConfigDirty();
            return MSP_RESULT_ERROR;
        }

        // This is going to take some time and won't be done where real-time performance is needed so
        // ignore how long it takes to avoid confusing the scheduler
        schedulerIgnoreTaskStateTime();

#if defined(USE_MSP_OVER_TELEMETRY)
        if (featureIsEnabled(FEATURE_RX_SPI) && srcDesc == getMspTelemetryDescriptor()) {
            dispatchAdd(&writeReadEepromEntry, MSP_DISPATCH_DELAY_US);
        } else
#endif
        {
            writeReadEeprom(NULL);
        }

        break;

#ifdef USE_BLACKBOX
    case MSP_SET_BLACKBOX_CONFIG:
        // Don't allow config to be updated while Blackbox is logging
        if (blackboxMayEditConfig()) {
            blackboxConfigMutable()->device = sbufReadU8(src);
            blackboxConfigMutable()->mode = sbufReadU8(src);
            blackboxConfigMutable()->denom = sbufReadU16(src);
            blackboxConfigMutable()->fields = sbufReadU32(src);
            if (sbufBytesRemaining(src) >= 3) {
                blackboxConfigMutable()->initialEraseFreeSpaceKiB = sbufReadU16(src);
                blackboxConfigMutable()->rollingErase = sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 1) {
                blackboxConfigMutable()->gracePeriod = sbufReadU8(src);
            }
        }
        break;
#endif

#ifdef USE_VTX_COMMON
    case MSP_SET_VTX_CONFIG:
        {
            vtxDevice_t *vtxDevice = vtxCommonDevice();
            vtxDevType_e vtxType = VTXDEV_UNKNOWN;
            if (vtxDevice) {
                vtxType = vtxCommonGetDeviceType(vtxDevice);
            }
            uint16_t newFrequency = sbufReadU16(src);
            if (newFrequency <= VTXCOMMON_MSP_BANDCHAN_CHKVAL) {  // Value is band and channel
                const uint8_t newBand = (newFrequency / 8) + 1;
                const uint8_t newChannel = (newFrequency % 8) + 1;
                vtxSettingsConfigMutable()->band = newBand;
                vtxSettingsConfigMutable()->channel = newChannel;
                vtxSettingsConfigMutable()->freq = vtxCommonLookupFrequency(vtxDevice, newBand, newChannel);
            } else if (newFrequency <= VTX_SETTINGS_MAX_FREQUENCY_MHZ) { // Value is frequency in MHz
                vtxSettingsConfigMutable()->band = 0;
                vtxSettingsConfigMutable()->freq = newFrequency;
            }

            if (sbufBytesRemaining(src) >= 2) {
                vtxSettingsConfigMutable()->power = sbufReadU8(src);
                const uint8_t newPitmode = sbufReadU8(src);
                if (vtxType != VTXDEV_UNKNOWN) {
                    // Delegate pitmode to vtx directly
                    unsigned vtxCurrentStatus;
                    vtxCommonGetStatus(vtxDevice, &vtxCurrentStatus);
                    if ((bool)(vtxCurrentStatus & VTX_STATUS_PIT_MODE) != (bool)newPitmode) {
                        vtxCommonSetPitMode(vtxDevice, newPitmode);
                    }
                }
            }

            if (sbufBytesRemaining(src)) {
                    vtxSettingsConfigMutable()->lowPowerDisarm = sbufReadU8(src);
            }

            // API version 1.42 - this parameter kept separate since clients may already be supplying
            if (sbufBytesRemaining(src) >= 2) {
                vtxSettingsConfigMutable()->pitModeFreq = sbufReadU16(src);
            }

            // API version 1.42 - extensions for non-encoded versions of the band, channel or frequency
            if (sbufBytesRemaining(src) >= 4) {
                // Added standalone values for band, channel and frequency to move
                // away from the flawed encoded combined method originally implemented.
                uint8_t newBand = sbufReadU8(src);
                const uint8_t newChannel = sbufReadU8(src);
                uint16_t newFreq = sbufReadU16(src);
                if (newBand) {
                    newFreq = vtxCommonLookupFrequency(vtxDevice, newBand, newChannel);
                }
                vtxSettingsConfigMutable()->band = newBand;
                vtxSettingsConfigMutable()->channel = newChannel;
                vtxSettingsConfigMutable()->freq = newFreq;
            }

            // API version 1.42 - extensions for vtxtable support
            if (sbufBytesRemaining(src) >= 4) {
#ifdef USE_VTX_TABLE
                const uint8_t newBandCount = sbufReadU8(src);
                const uint8_t newChannelCount = sbufReadU8(src);
                const uint8_t newPowerCount = sbufReadU8(src);

                if ((newBandCount > VTX_TABLE_MAX_BANDS) ||
                    (newChannelCount > VTX_TABLE_MAX_CHANNELS) ||
                    (newPowerCount > VTX_TABLE_MAX_POWER_LEVELS)) {
                    return MSP_RESULT_ERROR;
                }
                vtxTableConfigMutable()->bands = newBandCount;
                vtxTableConfigMutable()->channels = newChannelCount;
                vtxTableConfigMutable()->powerLevels = newPowerCount;

                // boolean to determine whether the vtxtable should be cleared in
                // expectation that the detailed band/channel and power level messages
                // will follow to repopulate the tables
                if (sbufReadU8(src)) {
                    for (int i = 0; i < VTX_TABLE_MAX_BANDS; i++) {
                        vtxTableConfigClearBand(vtxTableConfigMutable(), i);
                        vtxTableConfigClearChannels(vtxTableConfigMutable(), i, 0);
                    }
                    vtxTableConfigClearPowerLabels(vtxTableConfigMutable(), 0);
                    vtxTableConfigClearPowerValues(vtxTableConfigMutable(), 0);
                }
#else
                sbufReadU8(src);
                sbufReadU8(src);
                sbufReadU8(src);
                sbufReadU8(src);
#endif
            }
        }
        break;
#endif

#ifdef USE_VTX_TABLE
    case MSP_SET_VTXTABLE_BAND:
        {
            char bandName[VTX_TABLE_BAND_NAME_LENGTH + 1];
            memset(bandName, 0, VTX_TABLE_BAND_NAME_LENGTH + 1);
            uint16_t frequencies[VTX_TABLE_MAX_CHANNELS];
            const uint8_t band = sbufReadU8(src);
            const uint8_t bandNameLength = sbufReadU8(src);
            for (int i = 0; i < bandNameLength; i++) {
                const char nameChar = sbufReadU8(src);
                if (i < VTX_TABLE_BAND_NAME_LENGTH) {
                    bandName[i] = toupper(nameChar);
                }
            }
            const char bandLetter = toupper(sbufReadU8(src));
            const bool isFactoryBand = (bool)sbufReadU8(src);
            const uint8_t channelCount = sbufReadU8(src);
            for (int i = 0; i < channelCount; i++) {
                const uint16_t frequency = sbufReadU16(src);
                if (i < vtxTableConfig()->channels) {
                    frequencies[i] = frequency;
                }
            }

            if (band > 0 && band <= vtxTableConfig()->bands) {
                vtxTableStrncpyWithPad(vtxTableConfigMutable()->bandNames[band - 1], bandName, VTX_TABLE_BAND_NAME_LENGTH);
                vtxTableConfigMutable()->bandLetters[band - 1] = bandLetter;
                vtxTableConfigMutable()->isFactoryBand[band - 1] = isFactoryBand;
                for (int i = 0; i < vtxTableConfig()->channels; i++) {
                    vtxTableConfigMutable()->frequency[band - 1][i] = frequencies[i];
                }
                // If this is the currently selected band then reset the frequency
                if (band == vtxSettingsConfig()->band) {
                    uint16_t newFreq = 0;
                    if (vtxSettingsConfig()->channel > 0 && vtxSettingsConfig()->channel <= vtxTableConfig()->channels) {
                        newFreq = frequencies[vtxSettingsConfig()->channel - 1];
                    }
                    vtxSettingsConfigMutable()->freq = newFreq;
                }
                vtxTableNeedsInit = true;  // reinintialize vtxtable after eeprom write
            } else {
                return MSP_RESULT_ERROR;
            }
        }
        break;

    case MSP_SET_VTXTABLE_POWERLEVEL:
        {
            char powerLevelLabel[VTX_TABLE_POWER_LABEL_LENGTH + 1];
            memset(powerLevelLabel, 0, VTX_TABLE_POWER_LABEL_LENGTH + 1);
            const uint8_t powerLevel = sbufReadU8(src);
            const uint16_t powerValue = sbufReadU16(src);
            const uint8_t powerLevelLabelLength = sbufReadU8(src);
            for (int i = 0; i < powerLevelLabelLength; i++) {
                const char labelChar = sbufReadU8(src);
                if (i < VTX_TABLE_POWER_LABEL_LENGTH) {
                    powerLevelLabel[i] = toupper(labelChar);
                }
            }

            if (powerLevel > 0 && powerLevel <= vtxTableConfig()->powerLevels) {
                vtxTableConfigMutable()->powerValues[powerLevel - 1] = powerValue;
                vtxTableStrncpyWithPad(vtxTableConfigMutable()->powerLabels[powerLevel - 1], powerLevelLabel, VTX_TABLE_POWER_LABEL_LENGTH);
                vtxTableNeedsInit = true;  // reinintialize vtxtable after eeprom write
            } else {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif

#ifdef USE_DSHOT
    case MSP2_SEND_DSHOT_COMMAND:
        {
            const bool armed = ARMING_FLAG(ARMED);

            if (!armed) {
                const uint8_t commandType = sbufReadU8(src);
                const uint8_t motorIndex = sbufReadU8(src);
                const uint8_t commandCount = sbufReadU8(src);

                if (DSHOT_CMD_TYPE_BLOCKING == commandType) {
                    motorDisable();
                }

                for (uint8_t i = 0; i < commandCount; i++) {
                    const uint8_t commandIndex = sbufReadU8(src);
                    dshotCommandWrite(motorIndex, getMotorCount(), commandIndex, commandType);
                }

                if (DSHOT_CMD_TYPE_BLOCKING == commandType) {
                    motorEnable();
                }
            }
        }
        break;
#endif

#ifdef USE_CAMERA_CONTROL
    case MSP_CAMERA_CONTROL:
        {
            if (ARMING_FLAG(ARMED)) {
                return MSP_RESULT_ERROR;
            }

            const uint8_t key = sbufReadU8(src);
            cameraControlKeyPress(key, 0);
        }
        break;
#endif

    case MSP_SET_ARMING_DISABLED:
        {
            const uint8_t command = sbufReadU8(src);
            if (command) {
                mspArmingDisableByDescriptor(srcDesc);
                setArmingDisabled(ARMING_DISABLED_MSP);
                if (ARMING_FLAG(ARMED)) {
                    disarm(DISARM_REASON_ARMING_DISABLED);
                }
            } else {
                mspArmingEnableByDescriptor(srcDesc);
                if (mspIsMspArmingEnabled()) {
                    unsetArmingDisabled(ARMING_DISABLED_MSP);
                }
            }
        }
        break;

#ifdef USE_FLASHFS
    case MSP_DATAFLASH_ERASE:
        blackboxErase();
        break;
#endif

#ifdef USE_GPS
    case MSP_SET_RAW_GPS:
        gpsSetFixState(sbufReadU8(src));
        gpsSol.numSat = sbufReadU8(src);
        gpsSol.llh.lat = sbufReadU32(src);
        gpsSol.llh.lon = sbufReadU32(src);
        gpsSol.llh.altCm = sbufReadU16(src) * 100; // alt changed from 1m to 0.01m per lsb since MSP API 1.39 by RTH. Received MSP altitudes in 1m per lsb have to upscaled.
        gpsSol.groundSpeed = sbufReadU16(src);
        GPS_update |= GPS_MSP_UPDATE;        // MSP data signalisation to GPS functions
        break;
#endif // USE_GPS
    case MSP_SET_FEATURE_CONFIG:
        featureConfigReplace(sbufReadU32(src));
        break;

#ifdef USE_BEEPER
    case MSP_SET_BEEPER_CONFIG:
        beeperConfigMutable()->beeper_off_flags = sbufReadU32(src);
        if (sbufBytesRemaining(src) >= 1) {
            beeperConfigMutable()->dshotBeaconTone = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 4) {
            beeperConfigMutable()->dshotBeaconOffFlags = sbufReadU32(src);
        }
        break;
#endif

    case MSP_SET_BOARD_ALIGNMENT_CONFIG:
        boardAlignmentMutable()->rollDegrees = sbufReadU16(src);
        boardAlignmentMutable()->pitchDegrees = sbufReadU16(src);
        boardAlignmentMutable()->yawDegrees = sbufReadU16(src);
        // Apply live so a reverted board auto-align result takes effect
        if (!ARMING_FLAG(ARMED)) {
            initBoardAlignment(boardAlignment());
        }
        break;

    case MSP_SET_MIXER_CONFIG:
        mixerConfigMutable()->main_rotor_dir = sbufReadU8(src);
        mixerConfigMutable()->tail_rotor_mode = sbufReadU8(src);
        mixerConfigMutable()->tail_motor_idle = sbufReadU8(src);
        mixerConfigMutable()->tail_center_trim = sbufReadU16(src);
        mixerConfigMutable()->swash_type = sbufReadU8(src);
        mixerConfigMutable()->swash_ring = sbufReadU8(src);
        mixerConfigMutable()->swash_phase = sbufReadU16(src);
        mixerConfigMutable()->swash_pitch_limit = sbufReadU16(src);
        mixerConfigMutable()->swash_trim[0] = sbufReadU16(src);
        mixerConfigMutable()->swash_trim[1] = sbufReadU16(src);
        mixerConfigMutable()->swash_trim[2] = sbufReadU16(src);
        mixerConfigMutable()->swash_tta_precomp = sbufReadU8(src);
        mixerConfigMutable()->swash_geo_correction = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 2) {
            mixerConfigMutable()->collective_tilt_correction_pos = sbufReadS8(src);
            mixerConfigMutable()->collective_tilt_correction_neg = sbufReadS8(src);
            if (sbufBytesRemaining(src) >= 1) {
                mixerConfigMutable()->tail_motor_lead = constrain(sbufReadU8(src), 0, 250);
            }
        }
        mixerInitConfig();
        mixerUpdateMapping();
        break;

    case MSP_SET_MIXER_INPUT:
        i = sbufReadU8(src);
        if (i >= MIXER_INPUT_COUNT) {
            return MSP_RESULT_ERROR;
        }
        mixerInputsMutable(i)->rate = sbufReadU16(src);
        mixerInputsMutable(i)->min = sbufReadU16(src);
        mixerInputsMutable(i)->max = sbufReadU16(src);
        break;

    case MSP_SET_MIXER_RULE:
        // payload: U8 idx, U8 oper, U8 input, U8 output, U16 offset,
        // U16 weight. The rule is applied live, so refuse a short payload
        // and anything that does not index a valid mixer input or output.
        if (dataSize < 8) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        if (i >= MIXER_RULE_COUNT) {
            return MSP_RESULT_ERROR;
        }
        {
            const uint8_t oper = sbufReadU8(src);
            const uint8_t input = sbufReadU8(src);
            const uint8_t output = sbufReadU8(src);
            if (oper >= MIXER_OP_COUNT || input >= MIXER_INPUT_COUNT || output >= MIXER_OUTPUT_COUNT) {
                return MSP_RESULT_ERROR;
            }
            mixerRulesMutable(i)->oper = oper;
            mixerRulesMutable(i)->input = input;
            mixerRulesMutable(i)->output = output;
        }
        mixerRulesMutable(i)->offset = sbufReadU16(src);
        mixerRulesMutable(i)->weight = sbufReadU16(src);
        mixerUpdateMapping();
        break;

    case MSP_SET_MIXER_OVERRIDE:
        // payload: U8 idx + U16 value, optional U16 timeout ms (the
        // override lapses unless re-sent). Any other length is refused.
        if (dataSize != 3 && dataSize != 5) {
            return MSP_RESULT_ERROR;
        }
        i = sbufReadU8(src);
        if (i >= MIXER_INPUT_COUNT) {
            return MSP_RESULT_ERROR;
        }
        {
            const int16_t value = sbufReadU16(src);
            if (dataSize == 5) {
                mixerSetOverrideTimed(i, value, sbufReadU16(src));
            } else {
                mixerSetOverride(i, value);
            }
        }
        break;

    case MSP_SET_RX_CONFIG:
        // Make sure ELRS commands don't confuse us
        if (sbufBytesRemaining(src) >= 7) {
            rxConfigMutable()->serialrx_provider = sbufReadU8(src);
            rxConfigMutable()->serialrx_inverted = sbufReadU8(src);
            rxConfigMutable()->halfDuplex = sbufReadU8(src);
            rxConfigMutable()->rx_pulse_min = sbufReadU16(src);
            rxConfigMutable()->rx_pulse_max = sbufReadU16(src);
            if (sbufBytesRemaining(src) >= 6) {
                sbufReadU8(src);
                sbufReadU32(src);
                sbufReadU8(src);
            }
            if (sbufBytesRemaining(src) >= 1) {
                rxConfigMutable()->pinSwap = sbufReadU8(src);
            }
        }
    #ifdef USE_RX_SPI
        if (sbufBytesRemaining(src) >= 6) {
            rxSpiConfigMutable()->rx_spi_protocol = sbufReadU8(src);
            rxSpiConfigMutable()->rx_spi_id = sbufReadU32(src);
            rxSpiConfigMutable()->rx_spi_rf_channel_count = sbufReadU8(src);
        }
    #endif
        break;

    case MSP_SET_FAILSAFE_CONFIG:
        failsafeConfigMutable()->failsafe_delay = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_off_delay = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_throttle = sbufReadU16(src);
        failsafeConfigMutable()->failsafe_switch_mode = sbufReadU8(src);
        failsafeConfigMutable()->failsafe_throttle_low_delay = sbufReadU16(src);
        failsafeConfigMutable()->failsafe_procedure = sbufReadU8(src);
        break;

    case MSP_SET_RXFAIL_CONFIG:
        i = sbufReadU8(src);
        if (i < MAX_SUPPORTED_RC_CHANNEL_COUNT) {
            rxFailsafeChannelConfigsMutable(i)->mode = sbufReadU8(src);
            rxFailsafeChannelConfigsMutable(i)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(sbufReadU16(src));
        } else {
            return MSP_RESULT_ERROR;
        }
        break;

    case MSP_SET_RSSI_CONFIG:
        rxConfigMutable()->rssi_channel = sbufReadU8(src);
        rxConfigMutable()->rssi_scale = sbufReadU8(src);
        rxConfigMutable()->rssi_invert = sbufReadU8(src);
        rxConfigMutable()->rssi_offset = sbufReadU8(src);
        break;

    case MSP_SET_RX_MAP:
        for (int i = 0; i < RX_MAPPABLE_CHANNEL_COUNT; i++) {
            rxConfigMutable()->rcmap[i] = sbufReadU8(src);
        }
        break;

    case MSP_SET_RC_CONFIG:
        rcControlsConfigMutable()->rc_center = sbufReadU16(src);
        rcControlsConfigMutable()->rc_deflection = sbufReadU16(src);
        sbufReadU16(src); // rcControlsConfigMutable()->rc_arm_throttle
        rcControlsConfigMutable()->rc_min_throttle = sbufReadU16(src);
        rcControlsConfigMutable()->rc_max_throttle = sbufReadU16(src);
        rcControlsConfigMutable()->rc_deadband = sbufReadU8(src);
        rcControlsConfigMutable()->rc_yaw_deadband = sbufReadU8(src);
        break;

    case MSP_SET_TELEMETRY_CONFIG:
        telemetryConfigMutable()->telemetry_inverted = sbufReadU8(src);
        telemetryConfigMutable()->halfDuplex = sbufReadU8(src);
        sbufReadU32(src); // was telemetryConfigMutable()->enableSensors
        if (sbufBytesRemaining(src) >= 1) {
            telemetryConfigMutable()->pinSwap = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= 5 + TELEM_SENSOR_SLOT_COUNT) {
            telemetryConfigMutable()->crsf_telemetry_mode = sbufReadU8(src);
            telemetryConfigMutable()->crsf_telemetry_link_rate = sbufReadU16(src);
            telemetryConfigMutable()->crsf_telemetry_link_ratio = sbufReadU16(src);
            for (int i = 0; i < TELEM_SENSOR_SLOT_COUNT; i++) {
                telemetryConfigMutable()->telemetry_sensors[i] = sbufReadU8(src);
            }
        }
        break;

    case MSP_SET_SERIAL_CONFIG:
        {
            const uint8_t portConfigSize = 1 + 4 + 4;
            if (dataSize % portConfigSize != 0) {
                return MSP_RESULT_ERROR;
            }

            uint8_t portCount = dataSize / portConfigSize;

            while (portCount-- > 0) {
                uint8_t identifier = sbufReadU8(src);
                serialPortConfig_t *portConfig = serialFindPortConfigurationMutable(identifier);
                if (!portConfig) {
                    return MSP_RESULT_ERROR;
                }

                portConfig->identifier = identifier;
                portConfig->functionMask = sbufReadU32(src);
                portConfig->msp_baudrateIndex = sbufReadU8(src);
                portConfig->gps_baudrateIndex = sbufReadU8(src);
                portConfig->telemetry_baudrateIndex = sbufReadU8(src);
                portConfig->blackbox_baudrateIndex = sbufReadU8(src);
            }
        }
        break;

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_SET_LED_COLORS:
        for (int i = 0; i < LED_CONFIGURABLE_COLOR_COUNT; i++) {
            hsvColor_t *color = &ledStripStatusModeConfigMutable()->colors[i];
            color->h = sbufReadU16(src);
            color->s = sbufReadU8(src);
            color->v = sbufReadU8(src);
        }
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_SET_LED_STRIP_CONFIG:
        {
            i = sbufReadU8(src);
            if (i >= LED_MAX_STRIP_LENGTH || dataSize != (1 + 8)) {
                return MSP_RESULT_ERROR;
            }
#ifdef USE_LED_STRIP_STATUS_MODE
            ledConfig_t *ledConfig = &ledStripStatusModeConfigMutable()->ledConfigs[i];
            *ledConfig = sbufReadU64(src);
            reevaluateLedConfig();
#else
            sbufReadU64(src);
#endif
            // API 1.41 - selected ledstrip_profile
            if (sbufBytesRemaining(src) >= 1) {
                ledStripConfigMutable()->ledstrip_profile = sbufReadU8(src);
            }
        }
        break;
#endif

#ifdef USE_LED_STRIP_STATUS_MODE
    case MSP_SET_LED_STRIP_MODECOLOR:
        {
            ledModeIndex_e modeIdx = sbufReadU8(src);
            int funIdx = sbufReadU8(src);
            int color = sbufReadU8(src);

            if (!setModeColor(modeIdx, funIdx, color)) {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif

#ifdef USE_LED_STRIP
    case MSP_SET_LED_STRIP_SETTINGS:
        ledStripConfigMutable()->ledstrip_beacon_armed_only = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_beacon_color = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_beacon_percent = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_beacon_period_ms = sbufReadU16(src);
        ledStripConfigMutable()->ledstrip_blink_period_ms = sbufReadU16(src);
        ledStripConfigMutable()->ledstrip_brightness = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_fade_rate = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_flicker_rate = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_grb_rgb = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_profile = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_race_color = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_visual_beeper = sbufReadU8(src);
        ledStripConfigMutable()->ledstrip_visual_beeper_color = sbufReadU8(src);
        break;
#endif

#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)
    case MSP_SET_BUS_SERVO_CONFIG: {
        // Validate payload length: need at least 2 bytes (index + sourceType)
        if (sbufBytesRemaining(src) < 2) {
            return MSP_RESULT_ERROR;
        }
        
        // Read and validate index
        uint8_t index = sbufReadU8(src);
        if (index >= BUS_SERVO_CHANNELS) {
            return MSP_RESULT_ERROR;
        }
        
        // Read sourceType
        uint8_t sourceType = sbufReadU8(src);
        
        // Apply configuration
        busServoConfigMutable()->sourceType[index] = sourceType;
        break;
    }
#endif

    case MSP_SET_NAME:
        memset(pilotConfigMutable()->name, 0, ARRAYLEN(pilotConfig()->name));
        for (unsigned int i = 0; i < MIN(MAX_NAME_LENGTH, dataSize); i++) {
            pilotConfigMutable()->name[i] = sbufReadU8(src);
        }
#ifdef USE_OSD
        osdAnalyzeActiveElements();
#endif
        break;

    case MSP_SET_PILOT_CONFIG:
        // Introduced in MSP API 12.7
        pilotConfigMutable()->modelId = sbufReadU8(src);
        pilotConfigMutable()->modelParam1Type = sbufReadU8(src);
        pilotConfigMutable()->modelParam1Value = sbufReadU16(src);
        pilotConfigMutable()->modelParam2Type = sbufReadU8(src);
        pilotConfigMutable()->modelParam2Value = sbufReadU16(src);
        pilotConfigMutable()->modelParam3Type = sbufReadU8(src);
        pilotConfigMutable()->modelParam3Value = sbufReadU16(src);
        if (sbufBytesRemaining(src) >= 4) {
            // Introduced in MSP API 12.9
            pilotConfigMutable()->modelFlags = sbufReadU32(src);
        }
        break;

    case MSP_SET_FLIGHT_STATS:
        // Introduced in MSP API 12.9
        statsConfigMutable()->stats_total_flights = sbufReadU32(src);
        statsConfigMutable()->stats_total_time_s = sbufReadU32(src);
        statsConfigMutable()->stats_total_dist_m = sbufReadU32(src);
        statsConfigMutable()->stats_min_armed_time_s = sbufReadS8(src);
        break;

#ifdef USE_RTC_TIME
    case MSP_SET_RTC:
        {
            // Use seconds and milliseconds to make senders
            // easier to implement. Generating a 64 bit value
            // might not be trivial in some platforms.
            int32_t secs = (int32_t)sbufReadU32(src);
            uint16_t millis = sbufReadU16(src);
            rtcTime_t t = rtcTimeMake(secs, millis);
            rtcSet(&t);
        }

        break;
#endif

    case MSP_SET_TX_INFO:
        setRssiMsp(sbufReadU8(src));

        break;

#ifdef USE_FBUS_MASTER
    case MSP_SET_XACT_SCAN:
        // Start a new sensor discovery phase on the FBUS master link. Not while armed: a
        // rescan drops the discovered telemetry sensors until they are found again.
        if (!fbusMasterIsEnabled() || ARMING_FLAG(ARMED)) {
            return MSP_RESULT_ERROR;
        }
        fbusXactStartSensorDiscovery();

        break;

    case MSP_SET_XACT_PARAMS:
        // SET all servo parameters for one discovered servo - collect from GUI, compare with
        // cache, write only differences. Field set mirrors FrSky's own "XAct" ETHOS Device
        // Config Lua script; workingMode/maxAngle are ignored unless the servo has already
        // reported (via a prior GET) that it supports them.
        // Request format: targetPhyID, then physicalId, appIdOffset, dataRate, range, direction,
        // pulseType, channel, center(signed), holdingStrength, operationSmoothing, deadband,
        // workingMode, maxAngle. targetPhyID selects which discovered servo to write to; the
        // "physicalId" value right after it is the new value to write into that servo's own
        // Physical ID field, and may differ from targetPhyID if the user is deliberately
        // re-addressing the servo. Refused while armed, so a servo's direction, center or
        // channel can't change in flight.
        if (fbusMasterIsEnabled() && !ARMING_FLAG(ARMED) && sbufBytesRemaining(src) >= 16) {
            const uint8_t phyID = sbufReadU8(src);
            xactServoParams_t params;

            if (fbusXactGetServoParams(phyID, &params)) {
                xactServoParams_t newParams;
                newParams.physicalId = sbufReadU8(src);
                newParams.appIdOffset = sbufReadU8(src);
                newParams.dataRate = sbufReadU16(src);
                newParams.range = sbufReadU8(src);
                newParams.direction = sbufReadU8(src);
                newParams.pulseType = sbufReadU8(src);
                newParams.channel = sbufReadU8(src);
                newParams.center = (int8_t)sbufReadU8(src);
                newParams.holdingStrength = sbufReadU8(src);
                newParams.operationSmoothing = sbufReadU8(src);
                newParams.deadband = sbufReadU8(src);
                newParams.workingMode = sbufReadU8(src);
                newParams.maxAngle = sbufReadU16(src);

                // Compare with cache and write only differences
                if (!fbusXactCompareAndWriteParams(phyID, &newParams)) {
                    return MSP_RESULT_ERROR;
                }
            } else {
                return MSP_RESULT_ERROR;
            }
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
#endif

#if defined(USE_BOARD_INFO)
    case MSP_SET_BOARD_INFO:
        if (!boardInformationIsSet()) {
            uint8_t length = sbufReadU8(src);
            char boardName[MAX_BOARD_NAME_LENGTH + 1];
            sbufReadData(src, boardName, MIN(length, MAX_BOARD_NAME_LENGTH));
            if (length > MAX_BOARD_NAME_LENGTH) {
                sbufAdvance(src, length - MAX_BOARD_NAME_LENGTH);
                length = MAX_BOARD_NAME_LENGTH;
            }
            boardName[length] = '\0';
            length = sbufReadU8(src);
            char boardDesign[MAX_BOARD_DESIGN_LENGTH + 1];
            sbufReadData(src, boardDesign, MIN(length, MAX_BOARD_DESIGN_LENGTH));
            if (length > MAX_BOARD_DESIGN_LENGTH) {
                sbufAdvance(src, length - MAX_BOARD_DESIGN_LENGTH);
                length = MAX_BOARD_DESIGN_LENGTH;
            }
            boardDesign[length] = '\0';
            length = sbufReadU8(src);
            char manufacturerId[MAX_MANUFACTURER_ID_LENGTH + 1];
            sbufReadData(src, manufacturerId, MIN(length, MAX_MANUFACTURER_ID_LENGTH));
            if (length > MAX_MANUFACTURER_ID_LENGTH) {
                sbufAdvance(src, length - MAX_MANUFACTURER_ID_LENGTH);
                length = MAX_MANUFACTURER_ID_LENGTH;
            }
            manufacturerId[length] = '\0';

            setBoardName(boardName);
            setBoardDesign(boardDesign);
            setManufacturerId(manufacturerId);
            persistBoardInformation();
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
#if defined(USE_SIGNATURE)
    case MSP_SET_SIGNATURE:
        if (!signatureIsSet()) {
            uint8_t signature[SIGNATURE_LENGTH];
            sbufReadData(src, signature, SIGNATURE_LENGTH);
            setSignature(signature);
            persistSignature();
        } else {
            return MSP_RESULT_ERROR;
        }

        break;
#endif
#endif // USE_BOARD_INFO
#if defined(USE_RX_BIND)
    case MSP2_BETAFLIGHT_BIND:
        if (!startRxBind()) {
            return MSP_RESULT_ERROR;
        }

        break;
#endif

    case MSP_SET_GOVERNOR_CONFIG:
        governorConfigMutable()->gov_mode = sbufReadU8(src);
        governorConfigMutable()->gov_startup_time = sbufReadU16(src);
        governorConfigMutable()->gov_spoolup_time = sbufReadU16(src);
        governorConfigMutable()->gov_tracking_time = sbufReadU16(src);
        governorConfigMutable()->gov_recovery_time = sbufReadU16(src);
        governorConfigMutable()->gov_throttle_hold_timeout = sbufReadU16(src);
        sbufReadU16(src); // governorConfigMutable()->gov_lost_headspeed_timeout
        governorConfigMutable()->gov_autorotation_timeout = sbufReadU16(src);
        sbufReadU16(src); // governorConfigMutable()->gov_autorotation_bailout_time
        sbufReadU16(src); // governorConfigMutable()->gov_autorotation_min_entry_time
        governorConfigMutable()->gov_handover_throttle = sbufReadU8(src);
        governorConfigMutable()->gov_pwr_filter = sbufReadU8(src);
        governorConfigMutable()->gov_rpm_filter = sbufReadU8(src);
        governorConfigMutable()->gov_tta_filter = sbufReadU8(src);
        governorConfigMutable()->gov_ff_filter = sbufReadU8(src);
        if (sbufBytesRemaining(src) >= 1) {
            sbufReadU8(src); // governorConfigMutable()->gov_spoolup_min_throttle
        }
        if (sbufBytesRemaining(src) >= 8) {
            governorConfigMutable()->gov_d_filter = sbufReadU8(src);
            governorConfigMutable()->gov_spooldown_time = sbufReadU16(src);
            governorConfigMutable()->gov_throttle_type = sbufReadU8(src);
            sbufReadS8(src);
            sbufReadS8(src);
            governorConfigMutable()->gov_idle_throttle = sbufReadU8(src);
            governorConfigMutable()->gov_auto_throttle = sbufReadU8(src);
        }
        if (sbufBytesRemaining(src) >= GOV_THROTTLE_CURVE_POINTS) {
            for (int i=0; i<GOV_THROTTLE_CURVE_POINTS; i++)
                governorConfigMutable()->gov_bypass_throttle[i] = sbufReadU8(src);
        }
        break;

    default:
        // we do not know how to handle the (valid) message, indicate error MSP $M!
        return MSP_RESULT_ERROR;
    }
    return MSP_RESULT_ACK;
}

static mspResult_e mspCommonProcessInCommand(mspDescriptor_t srcDesc, int16_t cmdMSP, sbuf_t *src, mspPostProcessFnPtr *mspPostProcessFn)
{
    UNUSED(mspPostProcessFn);
    const unsigned int dataSize = sbufBytesRemaining(src);
    UNUSED(dataSize); // maybe unused due to compiler options

    switch (cmdMSP) {
    case MSP_SET_VOLTAGE_METER_CONFIG: {
        uint8_t id = sbufReadU8(src);
        int index;
        for (index = 0; index < MAX_VOLTAGE_SENSOR_ADC; index++) {
            if (id == voltageSensorToMeterMap[index])
                break;
        }
        if (index < MAX_VOLTAGE_SENSOR_ADC) {
            voltageSensorADCConfigMutable(index)->scale = sbufReadU16(src);
            voltageSensorADCConfigMutable(index)->divider = sbufReadU16(src);
            voltageSensorADCConfigMutable(index)->divmul = sbufReadU8(src);
        } else {
            sbufReadU16(src);
            sbufReadU16(src);
            sbufReadU8(src);
        }
        break;
    }

    case MSP_SET_CURRENT_METER_CONFIG: {
        uint8_t id = sbufReadU8(src);
        int index;
        for (index = 0; index < MAX_CURRENT_SENSOR_ADC; index++) {
            if (id == currentSensorToMeterMap[index])
                break;
        }
        if (index < MAX_CURRENT_SENSOR_ADC) {
            currentSensorADCConfigMutable(index)->scale = sbufReadU16(src);
            currentSensorADCConfigMutable(index)->offset = sbufReadU16(src);
        } else {
            sbufReadU16(src);
            sbufReadU16(src);
        }
        break;
    }

    case MSP_SET_BATTERY_CONFIG: {
        // Legacy fields: values of the active battery profile
        const uint8_t profile = batteryConfig()->batteryProfile;
        batteryConfigMutable()->batteryCapacity[profile] = sbufReadU16(src);
        batteryConfigMutable()->batteryCellCount[profile] = sbufReadU8(src);
        batteryConfigMutable()->voltageMeterSource = sbufReadU8(src);
        batteryConfigMutable()->currentMeterSource = sbufReadU8(src);
        batteryConfigMutable()->vbatmincellvoltage[profile] = sbufReadU16(src);
        batteryConfigMutable()->vbatmaxcellvoltage[profile] = sbufReadU16(src);
        batteryConfigMutable()->vbatfullcellvoltage[profile] = sbufReadU16(src);
        batteryConfigMutable()->vbatwarningcellvoltage[profile] = sbufReadU16(src);
        batteryConfigMutable()->lvcPercentage = sbufReadU8(src);
        batteryConfigMutable()->consumptionWarningPercentage = sbufReadU8(src);
        // All battery profiles
        if (sbufBytesRemaining(src) >= 2 * BATTERY_PROFILE_COUNT) {
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->batteryCapacity[i] = sbufReadU16(src);
        }
        if (sbufBytesRemaining(src) >= 9 * BATTERY_PROFILE_COUNT) {
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->batteryCellCount[i] = sbufReadU8(src);
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->vbatmincellvoltage[i] = sbufReadU16(src);
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->vbatmaxcellvoltage[i] = sbufReadU16(src);
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->vbatfullcellvoltage[i] = sbufReadU16(src);
            for (int i = 0; i < BATTERY_PROFILE_COUNT; i++)
                batteryConfigMutable()->vbatwarningcellvoltage[i] = sbufReadU16(src);
        }
        break;
    }

#ifdef USE_SMARTFUEL
    case MSP2_SET_SMARTFUEL_CONFIG:
        batteryConfigMutable()->smartfuel_mode = sbufReadU8(src);
        batteryConfigMutable()->smartfuel_voltage_drop_rate = sbufReadU8(src);
        batteryConfigMutable()->smartfuel_charge_drop_rate = sbufReadU8(src);
        batteryConfigMutable()->smartfuel_sag_gain = sbufReadU8(src);
        smartFuelInit();
        break;
#endif

#ifdef USE_TUNE_ADVISOR
    case MSP2_CLEAR_TUNE_ADVISOR:
        tuneAdvisorReset();
        break;
#endif

#if defined(USE_FBUS_MASTER) || defined(USE_SPORT_MASTER)
    case MSP2_CLEAR_FBUS_SENSORS:
        fbusSensorClearObserved();
        break;
#endif

#ifdef USE_FBUS_MASTER
    case MSP2_SET_FBUS_MASTER_CONFIG:
        for (int i = 0; i < FBUS_MASTER_MAX_FORWARDED_SENSORS; i++) {
            fbusMasterConfigMutable()->forwardedSensors[i] = sbufReadU8(src);
        }
        // Forwarding buffers are only loaded from config at boot -- reload
        // them now so the change is live immediately, without a reboot.
        fbusSensorInitForwarding();
        break;
#endif

#ifdef USE_SRXL2_ESC
    case MSP2_SET_SRXL2_ESC_CONFIG: {
        // Same fields as MSP2_GET_SRXL2_ESC_CONFIG without the version byte.
        // Out-of-range values are repaired by validateAndFixSrxl2escConfig()
        // and the driver (an invalid motor 2 channel reads as off).
        // Exact length, so a GET-format payload (leading version byte) is refused.
        if (dataSize != 4) {
            return MSP_RESULT_ERROR;
        }
        const uint16_t throttleRateHz = sbufReadU16(src);
        srxl2escConfigMutable()->throttle_rate_hz = throttleRateHz;
        srxl2escConfigMutable()->telem_interval_frames = sbufReadU8(src);
        srxl2escConfigMutable()->motor2_channel = sbufReadU8(src);
#if defined(USE_MOTOR)
        // The driver follows the motor PWM rate, not throttle_rate_hz, and adopts a
        // change at runtime (capped at 250 Hz while the ESC is active), so the
        // requested rate goes there too. Only with an SRXL2 ESC: on the other
        // protocols the motor PWM rate is their own.
        if (isMotorProtocolSrxl2() && throttleRateHz != 0) {
            motorConfigMutable()->dev.motorPwmRate = constrain(throttleRateHz, 50, 2000);
        }
#endif
        break;
    }
#endif

    case MSP2_SET_AUX_CHANNEL_NAME: {
        if (dataSize < 1 || dataSize > 1 + AUX_CHANNEL_NAME_LENGTH) {
            return MSP_RESULT_ERROR;
        }
        const uint8_t channel = sbufReadU8(src);
        if (!setAuxChannelName(channel, (const char *)sbufPtr(src), dataSize - 1)) {
            return MSP_RESULT_ERROR;
        }
        break;
    }

    case MSP_SET_BATTERY_PROFILE:
        {
            uint8_t index = sbufReadU8(src);
            if (index < BATTERY_PROFILE_COUNT) {
                changeBatteryProfile(index);
            } else {
                return MSP_RESULT_ERROR;
            }
        }
        break;

#if defined(USE_OSD)
    case MSP_SET_OSD_CONFIG:
        {
            const uint8_t addr = sbufReadU8(src);

            if ((int8_t)addr == -1) {
                /* Set general OSD settings */
#ifdef USE_MAX7456
                vcdProfileMutable()->video_system = sbufReadU8(src);
#else
                sbufReadU8(src); // Skip video system
#endif
#if defined(USE_OSD)
                osdConfigMutable()->units = sbufReadU8(src);

                // Alarms
                osdConfigMutable()->rssi_alarm = sbufReadU8(src);
                osdConfigMutable()->cap_alarm = sbufReadU16(src);
                sbufReadU16(src); // Skip unused (previously fly timer)
                osdConfigMutable()->alt_alarm = sbufReadU16(src);

                if (sbufBytesRemaining(src) >= 2) {
                    /* Enabled warnings */
                    // API < 1.41 supports only the low 16 bits
                    osdConfigMutable()->enabledWarnings = sbufReadU16(src);
                }

                if (sbufBytesRemaining(src) >= 4) {
                    // 32bit version of enabled warnings (API >= 1.41)
                    osdConfigMutable()->enabledWarnings = sbufReadU32(src);
                }

                if (sbufBytesRemaining(src) >= 1) {
                    // API >= 1.41
                    // selected OSD profile
#ifdef USE_OSD_PROFILES
                    changeOsdProfileIndex(sbufReadU8(src));
#else
                    sbufReadU8(src);
#endif // USE_OSD_PROFILES
                }

                if (sbufBytesRemaining(src) >= 1) {
                    // API >= 1.41
                    // OSD stick overlay mode

#ifdef USE_OSD_STICK_OVERLAY
                    osdConfigMutable()->overlay_radio_mode = sbufReadU8(src);
#else
                    sbufReadU8(src);
#endif // USE_OSD_STICK_OVERLAY

                }

                if (sbufBytesRemaining(src) >= 2) {
                    // API >= 1.43
                    // OSD camera frame element width/height
                    osdConfigMutable()->camera_frame_width = sbufReadU8(src);
                    osdConfigMutable()->camera_frame_height = sbufReadU8(src);
                }
#endif
            } else if ((int8_t)addr == -2) {
#if defined(USE_OSD)
                // Timers
                uint8_t index = sbufReadU8(src);
                if (index > OSD_TIMER_COUNT) {
                  return MSP_RESULT_ERROR;
                }
                osdConfigMutable()->timers[index] = sbufReadU16(src);
#endif
                return MSP_RESULT_ERROR;
            } else {
#if defined(USE_OSD)
                const uint16_t value = sbufReadU16(src);

                /* Get screen index, 0 is post flight statistics, 1 and above are in flight OSD screens */
                const uint8_t screen = (sbufBytesRemaining(src) >= 1) ? sbufReadU8(src) : 1;

                if (screen == 0 && addr < OSD_STAT_COUNT) {
                    /* Set statistic item enable */
                    osdStatSetState(addr, (value != 0));
                } else if (addr < OSD_ITEM_COUNT) {
                    /* Set element positions */
                    osdElementConfigMutable()->item_pos[addr] = value;
                    osdAnalyzeActiveElements();
                } else {
                  return MSP_RESULT_ERROR;
                }
#else
                return MSP_RESULT_ERROR;
#endif
            }
        }
        break;

    case MSP_OSD_CHAR_WRITE:
        {
            osdCharacter_t chr;
            size_t osdCharacterBytes;
            uint16_t addr;
            if (dataSize >= OSD_CHAR_VISIBLE_BYTES + 2) {
                if (dataSize >= OSD_CHAR_BYTES + 2) {
                    // 16 bit address, full char with metadata
                    addr = sbufReadU16(src);
                    osdCharacterBytes = OSD_CHAR_BYTES;
                } else if (dataSize >= OSD_CHAR_BYTES + 1) {
                    // 8 bit address, full char with metadata
                    addr = sbufReadU8(src);
                    osdCharacterBytes = OSD_CHAR_BYTES;
                } else {
                    // 16 bit character address, only visible char bytes
                    addr = sbufReadU16(src);
                    osdCharacterBytes = OSD_CHAR_VISIBLE_BYTES;
                }
            } else {
                // 8 bit character address, only visible char bytes
                addr = sbufReadU8(src);
                osdCharacterBytes = OSD_CHAR_VISIBLE_BYTES;
            }
            for (unsigned ii = 0; ii < MIN(osdCharacterBytes, sizeof(chr.data)); ii++) {
                chr.data[ii] = sbufReadU8(src);
            }
            displayPort_t *osdDisplayPort = osdGetDisplayPort(NULL);
            if (!osdDisplayPort) {
                return MSP_RESULT_ERROR;
            }

            if (!displayWriteFontCharacter(osdDisplayPort, addr, &chr)) {
                return MSP_RESULT_ERROR;
            }
        }
        break;
#endif // OSD

    case MSP_SET_EXPERIMENTAL:
        /*
         * Receive your experimental parameters from LUA. Like:
         *
         * if (sbufBytesRemaining(src) >= 2) {
         *     currentPidProfile->yourFancyParameterA = sbufReadU8(src);
         *     currentPidProfile->yourFancyParameterB = sbufReadU8(src);
         * }
         */
        break;

    default:
        return mspProcessInCommand(srcDesc, cmdMSP, src);
    }
    return MSP_RESULT_ACK;
}

/*
 * Returns MSP_RESULT_ACK, MSP_RESULT_ERROR or MSP_RESULT_NO_REPLY
 */
mspResult_e mspFcProcessCommand(mspDescriptor_t srcDesc, mspPacket_t *cmd, mspPacket_t *reply, mspPostProcessFnPtr *mspPostProcessFn)
{
    int ret = MSP_RESULT_ACK;
    sbuf_t *dst = &reply->buf;
    sbuf_t *src = &cmd->buf;
    const int16_t cmdMSP = cmd->cmd;
    // initialize reply by default
    reply->cmd = cmd->cmd;

    if (mspCommonProcessOutCommand(cmdMSP, dst, mspPostProcessFn)) {
        ret = MSP_RESULT_ACK;
    } else if (mspProcessOutCommand(cmdMSP, dst)) {
        ret = MSP_RESULT_ACK;
    } else if ((ret = mspFcProcessOutCommandWithArg(srcDesc, cmdMSP, src, dst, mspPostProcessFn)) != MSP_RESULT_CMD_UNKNOWN) {
        /* ret */;
    } else if (cmdMSP == MSP_SET_PASSTHROUGH) {
        // Passthrough disables the motors or blocks the main loop
        if (ARMING_FLAG(ARMED)) {
            ret = MSP_RESULT_ERROR;
        } else {
            mspFcSetPassthroughCommand(dst, src, mspPostProcessFn);
            ret = MSP_RESULT_ACK;
        }
#ifdef USE_FLASHFS
    } else if (cmdMSP == MSP_DATAFLASH_READ) {
        mspFcDataFlashReadCommand(dst, src);
        ret = MSP_RESULT_ACK;
#endif
    } else {
        ret = mspCommonProcessInCommand(srcDesc, cmdMSP, src, mspPostProcessFn);
    }
    reply->result = ret;
    return ret;
}

void mspFcProcessReply(mspPacket_t *reply)
{
    //sbuf_t *src = &reply->buf;

    switch (reply->cmd) {
        default:
            break;
    }
}

void mspInit(void)
{
    initActiveBoxIds();
}
