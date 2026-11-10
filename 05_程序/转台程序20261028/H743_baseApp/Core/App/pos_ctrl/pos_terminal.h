#ifndef POS_TERMINAL_H
#define POS_TERMINAL_H

#include <math.h>

/* Explicit target opt-in. This is a controller experiment, not a proven
 * overshoot bound or a replacement for the remaining-distance brake envelope. */
#ifndef POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE
#define POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE 0u
#endif

#ifndef POS_CTRL_CH0_CALIBRATED_BRAKE_ENABLE
#define POS_CTRL_CH0_CALIBRATED_BRAKE_ENABLE 0u
#endif

/* CH0, PI=.35/25.2/0, jerk=10: 2026-11-09 D5 rate-to-zero at
 * +/-0.05 and +/-0.10 deg/s. Largest excess over integrated command
 * was equivalent to 2.17ms forward and 7.75ms reverse. These rounded
 * allowances supplement the nominal stop model, not the PID feedback.
 * The 20ms encoder check exceeded 0.00698 deg/s in none of the last
 * 500ms of these records; use 0.008 deg/s to confirm ongoing travel. */
#define POS_TERMINAL_CONFIRM_MS 20u
#define POS_TERMINAL_MIN_TRAVEL_SPEED 0.008
#define POS_TERMINAL_FORWARD_ALLOWANCE_S 0.003
#define POS_TERMINAL_REVERSE_ALLOWANCE_S 0.008

static inline double PosTerminal_BrakingAllowanceSeconds(double velocity)
{
    return velocity > 0.0 ? POS_TERMINAL_FORWARD_ALLOWANCE_S :
                            POS_TERMINAL_REVERSE_ALLOWANCE_S;
}

/* The tolerance boundary in the current direction is error*direction+tol.
 * Only pass through existing position feedback that asks for stronger
 * braking. Bound added reverse authority by the confirmed approach speed. */
static inline int PosTerminal_SelectProjected(double error, double measured,
                                              double confirmed, double governed,
                                              double requested, double tolerance,
                                              double stopping_distance,
                                              double *selected)
{
    if (selected == 0) return 0;
    *selected = governed;
    if (!isfinite(error) || !isfinite(measured) || !isfinite(confirmed) ||
        !isfinite(governed) || !isfinite(requested) || !isfinite(tolerance) ||
        !isfinite(stopping_distance) || tolerance <= 0.0 || stopping_distance <= 0.0)
        return 0;
    const double speed = fabs(confirmed);
    const double direction = confirmed > 0.0 ? 1.0 : -1.0;
    if (speed < POS_TERMINAL_MIN_TRAVEL_SPEED || direction * measured <= 0.0 ||
        stopping_distance <= tolerance + direction * error ||
        direction * requested >= speed)
        return 0;
    if (direction * requested < -speed) requested = -confirmed;
    if (direction * (requested - governed) > 0.0) return 0;
    *selected = requested;
    return 1;
}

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
