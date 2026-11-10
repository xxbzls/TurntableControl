#ifndef TT_VEL_PLL_H
#define TT_VEL_PLL_H

#include <stdint.h>

#define TT_VEL_PLL_BANDWIDTH_RAD_S 100.0f
#define TT_VEL_PLL_POLE_PER_MS     0.904837418f /* exp(-100 rad/s * 1 ms) */

typedef struct {
    float phase_offset_counts; /* Estimated position relative to the latest raw count. */
    float speed_counts_s;
} TT_VelPll;

static inline void TT_VelPllReset(TT_VelPll *pll)
{
    pll->phase_offset_counts = 0.0f;
    pll->speed_counts_s = 0.0f;
}

/* The caller supplies the signed, wrapped count difference and the elapsed
 * encoder time (1 to 20 ms). Keep the phase near zero to retain fractional
 * counts even near the top of a 25-bit encoder turn. */
static inline float TT_VelPllStep(TT_VelPll *pll, int32_t delta_counts, uint16_t elapsed_ms)
{
    float pole = TT_VEL_PLL_POLE_PER_MS;
    for (uint16_t i = 1u; i < elapsed_ms; ++i) pole *= TT_VEL_PLL_POLE_PER_MS;

    /* Place both discrete poles at exp(-bandwidth * dt), including after a
     * short sample gap. A fixed Euler gain at large dt would overcorrect. */
    const float dt = 0.001f * (float)elapsed_ms;
    const float phase_error = (float)delta_counts -
        (pll->phase_offset_counts + pll->speed_counts_s * dt);
    const float one_minus_pole = 1.0f - pole;
    pll->phase_offset_counts = -pole * pole * phase_error;
    pll->speed_counts_s += one_minus_pole * one_minus_pole * phase_error / dt;
    return pll->speed_counts_s;
}

#endif
