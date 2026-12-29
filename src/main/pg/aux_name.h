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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "types.h"
#include "platform.h"

#include "pg/pg.h"

#include "rx/rx.h"

// What each AUX channel is used for ("Arm", "Rescue"), shown by the Configurator
// and the CLI. Nothing in flight reads it.
#define AUX_CHANNEL_NAME_LENGTH 12

typedef struct auxChannelName_s {
    char name[AUX_CHANNEL_NAME_LENGTH + 1];     // always NUL-terminated, empty by default
} auxChannelName_t;

PG_DECLARE_ARRAY(auxChannelName_t, MAX_AUX_CHANNEL_COUNT, auxChannelNames);

// Sets the name of AUX channel `index` (0 = AUX1) from `len` bytes of `name`, which need
// not be NUL-terminated. Outer spaces are dropped. An empty name or "-" clears it.
// Returns false and keeps the old name if the new one is longer than
// AUX_CHANNEL_NAME_LENGTH, or has a character the CLI would not take back from a dump:
// anything outside printable ASCII, '#' (starts a comment) or '?' (completes a command).
bool setAuxChannelName(uint8_t index, const char *name, unsigned len);
