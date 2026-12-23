/*
 * matrix_gain.h: the one dB to linear rule of matrix crosspoints and output gains, so a gain sounds
 * the same however it was set.
 */
#ifndef MATRIX_GAIN_H
#define MATRIX_GAIN_H

#include <math.h>

static inline float matrix_db_to_linear(float db) {
    if (db <= -120.0f) return 0.0f;
    if (db > 80.0f) db = 80.0f;
    return powf(10.0f, db / 20.0f);
}

#endif // MATRIX_GAIN_H
