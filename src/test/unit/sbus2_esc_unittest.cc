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

#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
#include "sensors/sbus2_esc.h"
}

// sbus2SlotIds[] in telemetry/sbus2.c
static const uint8_t slotIds[SBUS2_SLOT_COUNT_TOTAL] = {
    0x03, 0x83, 0x43, 0xC3, 0x23, 0xA3, 0x63, 0xE3,
    0x13, 0x93, 0x53, 0xD3, 0x33, 0xB3, 0x73, 0xF3,
    0x0B, 0x8B, 0x4B, 0xCB, 0x2B, 0xAB, 0x6B, 0xEB,
    0x1B, 0x9B, 0x5B, 0xDB, 0x3B, 0xBB, 0x7B, 0xFB
};

static uint32_t slotMask(unsigned start, unsigned count)
{
    return ((1ULL << count) - 1) << start;
}

// SBM-2 slots from a bench log: MC-9200H/A, 6S pack measured at 22.7V,
// motor at 37% throttle
static void putEscBlock(uint16_t *slots, unsigned start)
{
    slots[start + 0] = 380;             // 3.80A
    slots[start + 1] = 2260;            // 22.60V
    slots[start + 2] = 25;              // 25mAh
    slots[start + 3] = 11008;           // 11008 RPM
    slots[start + 4] = 0x4020;          // 32°C
    slots[start + 5] = 0x00FF;
    slots[start + 6] = 37;              // 37%
    slots[start + 7] = 0;
}

TEST(Sbus2EscTest, SlotNumberMatchesSlotIds)
{
    for (int slot = 0; slot < SBUS2_SLOT_COUNT_TOTAL; slot++) {
        EXPECT_EQ(slot, sbus2SlotNumber(slotIds[slot]));
    }
}

TEST(Sbus2EscTest, SlotNumberRejectsOtherBytes)
{
    for (int id = 0; id < 256; id++) {
        if ((id & 0x07) != 0x03) {
            EXPECT_EQ(-1, sbus2SlotNumber(id));
        }
    }
}

TEST(Sbus2EscTest, DecodeSbm2Block)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};
    sbus2EscValues_t esc;

    putEscBlock(slots, 8);
    sbus2EscDecode(&slots[8], &esc);

    EXPECT_EQ(3800u, esc.current);
    EXPECT_EQ(22600u, esc.voltage);
    EXPECT_EQ(25u, esc.consumption);
    EXPECT_EQ(11008u, esc.rpm);
    EXPECT_EQ(320, esc.temperature);
    EXPECT_EQ(370, esc.throttle);
}

// The current sensor format sets bit 14 as a flag
TEST(Sbus2EscTest, DecodeCurrentIgnoresFlags)
{
    uint16_t block[SBUS2_ESC_SLOTS] = {};
    sbus2EscValues_t esc;

    block[0] = 0x4000 | 1234;
    sbus2EscDecode(block, &esc);

    EXPECT_EQ(12340u, esc.current);
}

TEST(Sbus2EscTest, DecodeTemperature)
{
    uint16_t block[SBUS2_ESC_SLOTS] = {};
    sbus2EscValues_t esc;

    block[4] = 0x4000 | 31;
    sbus2EscDecode(block, &esc);
    EXPECT_EQ(310, esc.temperature);

    block[4] = 0;
    sbus2EscDecode(block, &esc);
    EXPECT_EQ(0, esc.temperature);

    // negative, two's complement
    block[4] = (uint16_t)(-5 | 0x4000);
    sbus2EscDecode(block, &esc);
    EXPECT_EQ(-50, esc.temperature);
}

TEST(Sbus2EscTest, DecodeTemperatureDoesNotWrap)
{
    uint16_t block[SBUS2_ESC_SLOTS] = {};
    sbus2EscValues_t esc;

    block[4] = 0x3FFF;
    sbus2EscDecode(block, &esc);

    EXPECT_EQ(32760, esc.temperature);
}

TEST(Sbus2EscTest, FindBlockNothingSeen)
{
    EXPECT_EQ(-1, sbus2EscFindBlock(0));
    // slot 0 is the receiver's own
    EXPECT_EQ(-1, sbus2EscFindBlock(1));
}

TEST(Sbus2EscTest, FindBlockAtEachStart)
{
    for (unsigned start = 1; start + SBUS2_ESC_SLOTS <= SBUS2_SLOT_COUNT_TOTAL; start++) {
        EXPECT_EQ((int)start, sbus2EscFindBlock(slotMask(start, SBUS2_ESC_SLOTS)));
    }
}

TEST(Sbus2EscTest, FindBlockIgnoresSlotZero)
{
    EXPECT_EQ(8, sbus2EscFindBlock(slotMask(0, 1) | slotMask(8, SBUS2_ESC_SLOTS)));
}

TEST(Sbus2EscTest, FindBlockIncomplete)
{
    // slot 11 missing
    const uint32_t seen = slotMask(8, SBUS2_ESC_SLOTS) & ~slotMask(11, 1);

    EXPECT_EQ(-1, sbus2EscFindBlock(seen));
}

TEST(Sbus2EscTest, FindBlockPastLastSlot)
{
    // 7 slots from 25 up: no room for a block
    EXPECT_EQ(-1, sbus2EscFindBlock(slotMask(25, 7)));
}
