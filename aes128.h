// SPDX-License-Identifier: GPL-2.0-or-later
/* aes128.h — AES with a 128-bit key (FIPS-197), one block at a time.
 *
 * For the few blocks per telegram BidCoS needs: small instead of fast, and not
 * hardened against somebody who can measure how long it takes.
 */

#ifndef BUSMATIC_AES128_H
#define BUSMATIC_AES128_H

#include <stdint.h>

/* in and out may be the same block. */
void aes128_encrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void aes128_decrypt(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);

#endif
