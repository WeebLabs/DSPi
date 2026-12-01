/*
 * a52.h
 * Copyright (C) 2000-2003 Michel Lespinasse <walken@zoy.org>
 * Copyright (C) 1999-2000 Aaron Holtzman <aholtzma@ess.engr.uvic.ca>
 *
 * This file is part of a52dec, a free ATSC A-52 stream decoder.
 * Modified for DSPi (2026-10-22, 2026-11-29): float-only, static state,
 * caller-supplied block buffer, no CPU acceleration API; see ac3_decoder.h
 * for the DSPi wrapper.
 * See http://liba52.sourceforge.net/ for updates.
 *
 * a52dec is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * a52dec is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

#ifndef A52_H
#define A52_H

#include <stdint.h>

typedef float sample_t;
typedef float level_t;

typedef struct a52_state_s a52_state_t;
typedef struct a52_tables_s a52_tables_t;

#define A52_CHANNEL 0
#define A52_MONO 1
#define A52_STEREO 2
#define A52_3F 3
#define A52_2F1R 4
#define A52_3F1R 5
#define A52_2F2R 6
#define A52_3F2R 7
#define A52_CHANNEL1 8
#define A52_CHANNEL2 9
#define A52_DOLBY 10
#define A52_CHANNEL_MASK 15

#define A52_LFE 16
#define A52_ADJUST_LEVEL 32

/* delay holds 256 * 6 floats of IMDCT overlap history and must persist
 * across blocks.  a52_block() decodes into samples (256 * 6 floats, LFE row
 * first when present); nothing in samples is read from an earlier block.
 * tab receives the RAM table copies and must live as long as the state. */
void a52_init_static (a52_state_t * state, sample_t * delay,
		      a52_tables_t * tab);
int a52_syncinfo (const uint8_t * buf, int * flags,
		  int * sample_rate, int * bit_rate);
int a52_crc (const a52_state_t * state, uint8_t * buf, int len);
int a52_frame (a52_state_t * state, const uint8_t * buf, int * flags,
	       level_t * level, sample_t bias);
void a52_dynrng (a52_state_t * state,
		 level_t (* call) (level_t, void *), void * data);
int a52_block (a52_state_t * state, sample_t * samples);

#endif /* A52_H */
