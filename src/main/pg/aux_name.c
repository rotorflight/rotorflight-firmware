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

#include <string.h>

#include "types.h"
#include "platform.h"

#include "pg/pg_ids.h"
#include "pg/aux_name.h"

PG_REGISTER_ARRAY(auxChannelName_t, MAX_AUX_CHANNEL_COUNT, auxChannelNames, PG_AUX_CHANNEL_NAMES, 0);

bool setAuxChannelName(uint8_t index, const char *name, unsigned len)
{
    if (index >= MAX_AUX_CHANNEL_COUNT) {
        return false;
    }

    while (len > 0 && name[0] == ' ') {
        name++;
        len--;
    }
    while (len > 0 && name[len - 1] == ' ') {
        len--;
    }

    if (len == 1 && name[0] == '-') {
        len = 0;
    }

    if (len > AUX_CHANNEL_NAME_LENGTH) {
        return false;
    }
    for (unsigned i = 0; i < len; i++) {
        if (name[i] < 0x20 || name[i] > 0x7E || name[i] == '#' || name[i] == '?') {
            return false;
        }
    }

    auxChannelName_t *entry = auxChannelNamesMutable(index);
    memset(entry, 0, sizeof(*entry));
    memcpy(entry->name, name, len);

    return true;
}
