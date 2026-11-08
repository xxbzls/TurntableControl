#ifndef POS_TERMINAL_H
#define POS_TERMINAL_H

#include <math.h>

/* Explicit target opt-in. This is a controller experiment, not a proven
 * overshoot bound or a replacement for the remaining-distance brake envelope. */
#ifndef POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE
#define POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE 0u
#endif

/* The raw-difference/IIR path receives a new 1ms velocity observation. A
 * dormant moving-average length must not keep the terminal noise gate at 10ms
 * after that moving average has been disabled in the Keil target. */
static inline double PosTerminal_FeedbackSpanSeconds(unsigned average_enabled,
                                                     unsigned average_ms)
{
    return 0.001 * (double)(average_enabled ? average_ms : 1u);
}

/* Reset the recovery timer only for actual progress towards the target or a
 * crossing that requires a new anchor. Increasing error is motion away from
 * the target, and must not repeatedly suppress opposing-bias recovery. Invalid
 * inputs request a timer reset so they cannot start an unwind hint. */
static inline int PosRecovery_Progressed(double anchor_error, double error,
                                         double minimum_progress)
{
    if (!isfinite(anchor_error) || !isfinite(error) ||
        !isfinite(minimum_progress) || minimum_progress <= 0.0) return 1;
    return anchor_error * error <= 0.0 ||
           fabs(anchor_error) - fabs(error) >= minimum_progress;
}

/* Called ONLY for CH0 cascaded control after the reference has finished and
 * inside the existing small-error/low-speed terminal envelope.
 * Preserve the governed command unless the existing position feedback requests
 * MORE braking against the measured motion. Never bypass the governor to
 * accelerate further in that motion's direction. No new feedback gain is added.
 *
 * Inside the arrival window, also require enough measured speed to traverse
 * that window during one velocity measurement span. One encoder-count speed
 * is ignored. These are kinematic gates, not a motor/friction identification.
 */
static inline int PosTerminal_Select(double error, double velocity,
                                     double governed, double requested,
                                     double vmax, double tolerance,
                                     double window_s, double encoder_count_deg,
                                     double *selected)
{
    if (selected == 0) return 0;
    *selected = governed;
    if (!isfinite(error) || !isfinite(velocity) || !isfinite(governed) ||
        !isfinite(requested) || !isfinite(vmax) || !isfinite(tolerance) ||
        !isfinite(window_s) || !isfinite(encoder_count_deg) ||
        vmax <= 0.0 || tolerance <= 0.0 || window_s <= 0.0 || encoder_count_deg <= 0.0)
        return 0;
    if (fabs(velocity) * window_s <= encoder_count_deg) return 0;
    if (fabs(error) <= tolerance && fabs(velocity) * window_s <= tolerance) return 0;
    if (requested > vmax) requested = vmax;
    if (requested < -vmax) requested = -vmax;
    if (velocity * (requested - velocity) >= 0.0) return 0;
    if (velocity * (requested - governed) > 0.0) return 0;
    *selected = requested;
    return 1;
}

#endif
