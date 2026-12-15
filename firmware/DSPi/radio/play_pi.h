/*
 * play_pi.h: the clock estimate's PI law, shared by the Bluetooth and AirPlay playouts. One step a
 * one-second window; e_ms is how far the source runs ahead of the outputs, in ms.
 */
#ifndef PLAY_PI_H
#define PLAY_PI_H

#define PLAY_PI_KP       16.0f   // ppm per ms of error
#define PLAY_PI_KI       0.1f    // ppm per ms per second
#define PLAY_PI_TRIM_MAX 300     // ppm either way

static inline float play_pi_clamp(float v, float lim) { return v > lim ? lim : v < -lim ? -lim : v; }

// The trim the source's rate gets (positive: it runs fast), from the integrator it carries.
static inline void play_pi_step(float *integ, float *ppm, float e_ms) {
    *integ = play_pi_clamp(*integ + PLAY_PI_KI * e_ms, (float)PLAY_PI_TRIM_MAX);
    *ppm = play_pi_clamp(PLAY_PI_KP * e_ms + *integ, (float)PLAY_PI_TRIM_MAX);
}

#endif // PLAY_PI_H
