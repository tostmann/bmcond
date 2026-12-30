// SPDX-License-Identifier: GPL-2.0-or-later
/* bidcos_key.h — the key every BidCoS device leaves the factory with.
 *
 * It is the same in all of them and has been public for years, so it protects
 * nothing.  rfd refers to it as key number 0 and never tells it.
 */

#ifndef BUSMATIC_BIDCOS_KEY_H
#define BUSMATIC_BIDCOS_KEY_H

#include <stdint.h>

static const uint8_t bidcos_factory_key[16] = {
    0xa4, 0xe3, 0x75, 0xc6, 0xb0, 0x9f, 0xd1, 0x85,
    0xf2, 0x7c, 0x4e, 0x96, 0xfc, 0x27, 0x3a, 0xe4,
};

#endif
