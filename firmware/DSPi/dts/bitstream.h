/*
 * bitstream.h
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 * Copyright (C) 2000-2003 Michel Lespinasse <walken@zoy.org>
 * Copyright (C) 1999-2000 Aaron Holtzman <aholtzma@ess.engr.uvic.ca>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): const input, explicit byte swaps for a
 * little-endian host, DTS_HOT placement.
 * See http://www.videolan.org/developers/libdca.html for updates.
 *
 * libdca is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * libdca is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the
 * Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "the DTS bit reader assumes a little-endian host"
#endif

int dca_bitstream_init (dca_state_t * state, const uint8_t * buf,
                        int frame_bytes, int word_mode, int endian_mode);
uint32_t dca_bitstream_get_bh (dca_state_t * state, uint32_t num_bits);
uint32_t dca_bitstream_peek_bh (const dca_state_t * state, uint32_t num_bits);

DTS_HOT
static inline uint32_t bitstream_get (dca_state_t * state, uint32_t num_bits)
{
    uint32_t result;

    if (num_bits < state->bits_left) {
        result = (state->current_word << (32 - state->bits_left))
				      >> (32 - num_bits);

        state->bits_left -= num_bits;
        return result;
    }

    return dca_bitstream_get_bh (state, num_bits);
}

/* The next num_bits (1 to 16) without consuming them; bits past the frame's
 * last readable word read as zero (consuming them still flags overrun). */
DTS_HOT
static inline uint32_t bitstream_peek (const dca_state_t * state, uint32_t num_bits)
{
    if (num_bits <= state->bits_left)
        return (state->current_word << (32 - state->bits_left)) >> (32 - num_bits);
    return dca_bitstream_peek_bh (state, num_bits);
}
