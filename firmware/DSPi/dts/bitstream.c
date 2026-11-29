/*
 * bitstream.c
 * Copyright (C) 2004 Gildas Bazin <gbazin@videolan.org>
 * Copyright (C) 2000-2003 Michel Lespinasse <walken@zoy.org>
 * Copyright (C) 1999-2000 Aaron Holtzman <aholtzma@ess.engr.uvic.ca>
 *
 * This file is part of libdca, a free DTS Coherent Acoustics stream decoder.
 * Modified for DSPi (2026-11-29): const input, bounded reads (a reader
 * that passes the frame end reads zeros and flags overrun), 14-bit start
 * offsets counted in 14-bit words, DTS_HOT placement.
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

#include <stdint.h>

#include "dca_internal.h"
#include "bitstream.h"

int dca_bitstream_init (dca_state_t * state, const uint8_t * buf,
                        int frame_bytes, int word_mode, int bigendian_mode)
{
    uintptr_t align;

    align = (uintptr_t)buf & 3;
    if (!word_mode && (align & 1))
        return -1;
    state->buffer_start = (const uint32_t *) ((uintptr_t)buf - align);
    /* Whole words inside the frame plus the 4 bytes of slack it carries */
    state->buffer_end = (const uint32_t *)
        (((uintptr_t)buf + (uintptr_t)frame_bytes + 4) & ~(uintptr_t)3);
    state->overrun = 0;
    state->bits_left = 0;
    state->current_word = 0;
    state->word_mode = word_mode;
    state->bigendian_mode = bigendian_mode;
    bitstream_get (state, word_mode ? align * 8 : align / 2 * 14);
    return 0;
}

/* The next stream word in reading order (28 bits in 14-bit mode), or 0 past
 * the frame's last readable word. */
DTS_HOT
static inline uint32_t next_word (const dca_state_t * state)
{
    uint32_t tmp = 0, w;

    if (state->buffer_start < state->buffer_end)
        tmp = *state->buffer_start;

    if (state->bigendian_mode)
        w = __builtin_bswap32 (tmp);
    else
        w = (tmp >> 16) | (tmp << 16);

    if (!state->word_mode)
        w = (w & 0x00003FFF) | ((w & 0x3FFF0000 ) >> 2);
    return w;
}

DTS_HOT
static inline void bitstream_fill_current (dca_state_t * state)
{
    if (state->buffer_start >= state->buffer_end)
        state->overrun = 1;
    state->current_word = next_word (state);
    state->buffer_start++;
}

/* Bottom half of bitstream_peek: the current word runs out, so the rest come
 * from the next one, read without consuming it. */
DTS_HOT
uint32_t dca_bitstream_peek_bh (const dca_state_t * state, uint32_t num_bits)
{
    uint32_t bl = state->bits_left, need = num_bits - bl, hi = 0;
    uint32_t width = state->word_mode ? 32 : 28;

    if (bl)
        hi = (state->current_word << (32 - bl)) >> (32 - bl);
    return (hi << need) | (next_word (state) >> (width - need));
}

/*
 * The fast paths for _get is in the
 * bitstream.h header file so it can be inlined.
 *
 * The "bottom half" of this routine is suffixed _bh
 *
 * -ah
 */

DTS_HOT
uint32_t dca_bitstream_get_bh (dca_state_t * state, uint32_t num_bits)
{
    uint32_t result = 0;

    if (state->bits_left)
    {
	num_bits -= state->bits_left;
        result = ((state->current_word << (32 - state->bits_left)) >>
		  (32 - state->bits_left));
    }

    if ( !state->word_mode && num_bits > 28 ) {
        bitstream_fill_current (state);
	result = (result << 28) | state->current_word;
	num_bits -= 28;
    }

    bitstream_fill_current (state);

    if ( state->word_mode )
    {
        if (num_bits != 0)
	    result = (result << num_bits) |
	             (state->current_word >> (32 - num_bits));

	state->bits_left = 32 - num_bits;
    }
    else
    {
        if (num_bits != 0)
	    result = (result << num_bits) |
	             (state->current_word >> (28 - num_bits));

	state->bits_left = 28 - num_bits;
    }

    return result;
}
