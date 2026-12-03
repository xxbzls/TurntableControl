#ifndef TT_VEL_INTEGRAL_H
#define TT_VEL_INTEGRAL_H

/* Continuous dead zone for the I setpoint only. P/D still use the full
 * command and the measured velocity is NEVER dead-banded. Thus a moving
 * encoder can unwind I even inside the position tolerance band.
 * Inputs are finite; the ISR-only setter validates the nonnegative width. */
static inline float TT_IntegralCommand(float command, float deadband)
{
    if (deadband <= 0.0f) return command;
    if (command > deadband) return command - deadband;
    if (command < -deadband) return command + deadband;
    return 0.0f;
}

/* Preserve the existing stalled-error recovery hint. Before that hint becomes
 * eligible, a small terminal command already opposing I can request the SAME
 * bounded unwind. Never add bias, reverse it, or affect cruise/rate control. */
static inline int TT_IntegralRecoveryDirection(float command, float integral,
                                               float deadband, int stalled)
{
    if (stalled) return stalled;
    if (deadband > 0.0f && command * integral < 0.0f &&
        command <= deadband && command >= -deadband)
        return command > 0.0f ? 1 : -1;
    return 0;
}

/* Trial: even an aligned travel bias can remain after arrival. Only the
 * position writer's explicit inner-band request enables this release.
 * It shares the existing rate, cannot add I, and never changes speed mode. */
static inline int TT_IntegralBandReleaseDirection(float command, float integral,
                                                 float deadband, int requested)
{
    if (requested && deadband > 0.0f &&
        command <= deadband && command >= -deadband) {
        if (integral > 0.0f) return -1;
        if (integral < 0.0f) return 1;
    }
    return 0;
}

#endif
