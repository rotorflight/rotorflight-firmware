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

// A Kontronik / Scorpion block as send_scorpion_kontronik() sends it
static void putEscBlock(uint16_t *slots, unsigned start)
{
    slots[start + 0] = 4110 | 0x8000;   // 41.10V
    slots[start + 1] = 1330;            // 1330mAh
    slots[start + 2] = 2250 / 6;        // 2250 RPM
    slots[start + 3] = 13310;           // 133.10A
    slots[start + 4] = 41;              // 41°C
    slots[start + 5] = 21;              // 21°C
    slots[start + 6] = 650;             // 6.50A
    slots[start + 7] = 87;              // 87%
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

TEST(Sbus2EscTest, DecodeKontronikBlock)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};
    sbus2EscValues_t esc;

    putEscBlock(slots, 8);
    sbus2EscDecode(&slots[8], &esc);

    EXPECT_EQ(41100u, esc.voltage);
    EXPECT_EQ(1330u, esc.consumption);
    EXPECT_EQ(2250u, esc.rpm);
    EXPECT_EQ(133100u, esc.current);
    EXPECT_EQ(410, esc.temperature);
    EXPECT_EQ(210, esc.temperature2);
    EXPECT_EQ(6500u, esc.becCurrent);
    EXPECT_EQ(870, esc.pwm);
}

TEST(Sbus2EscTest, DecodeNegativeTemperature)
{
    uint16_t block[SBUS2_ESC_SLOTS] = {};
    sbus2EscValues_t esc;

    block[4] = (uint16_t)-5;
    block[5] = (uint16_t)-12;
    sbus2EscDecode(block, &esc);

    EXPECT_EQ(-50, esc.temperature);
    EXPECT_EQ(-120, esc.temperature2);
}

// A voltage-like value in a temperature slot: 3311 (and 3311 with bit 15)
// came out as -3242°C in a log, the *10 wrapping the int16
TEST(Sbus2EscTest, DecodeTemperatureDoesNotWrap)
{
    uint16_t block[SBUS2_ESC_SLOTS] = {};
    sbus2EscValues_t esc;

    block[4] = 3311;
    block[5] = 3311 | 0x8000;
    sbus2EscDecode(block, &esc);

    EXPECT_EQ(32760, esc.temperature);
    EXPECT_EQ(-32760, esc.temperature2);
}

TEST(Sbus2EscTest, FindBlockNothingSeen)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    EXPECT_EQ(-1, sbus2EscFindBlock(0, slots));
    // slot 0 is the receiver's own
    EXPECT_EQ(-1, sbus2EscFindBlock(1, slots));
}

TEST(Sbus2EscTest, FindBlockAtEachStart)
{
    for (unsigned start = 1; start + SBUS2_ESC_SLOTS <= SBUS2_SLOT_COUNT_TOTAL; start++) {
        uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

        putEscBlock(slots, start);
        EXPECT_EQ((int)start, sbus2EscFindBlock(slotMask(start, SBUS2_ESC_SLOTS), slots));
    }
}

TEST(Sbus2EscTest, FindBlockIgnoresSlotZero)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    putEscBlock(slots, 8);
    slots[0] = 0x8000 | 500;

    EXPECT_EQ(8, sbus2EscFindBlock(slotMask(0, 1) | slotMask(8, SBUS2_ESC_SLOTS), slots));
}

TEST(Sbus2EscTest, FindBlockByVoltageSlotAboveOtherSlots)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    // other answering slots below the block
    slots[4] = 100;
    slots[5] = 200;
    slots[6] = 300;
    slots[7] = 400;
    putEscBlock(slots, 8);

    EXPECT_EQ(8, sbus2EscFindBlock(slotMask(4, 12), slots));
}

TEST(Sbus2EscTest, FindBlockWithoutVoltageSlotTakesLowest)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    putEscBlock(slots, 12);
    slots[12] &= ~0x8000;

    EXPECT_EQ(12, sbus2EscFindBlock(slotMask(12, SBUS2_ESC_SLOTS), slots));
}

TEST(Sbus2EscTest, FindBlockIncomplete)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    putEscBlock(slots, 8);

    // slot 11 missing
    const uint32_t seen = slotMask(8, SBUS2_ESC_SLOTS) & ~slotMask(11, 1);

    EXPECT_EQ(-1, sbus2EscFindBlock(seen, slots));
}

TEST(Sbus2EscTest, FindBlockPastLastSlot)
{
    uint16_t slots[SBUS2_SLOT_COUNT_TOTAL] = {};

    // 7 slots from 25 up: no room for a block
    slots[25] = 0x8000 | 4110;

    EXPECT_EQ(-1, sbus2EscFindBlock(slotMask(25, 7), slots));
}
