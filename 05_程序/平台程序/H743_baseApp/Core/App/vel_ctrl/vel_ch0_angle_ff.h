#ifndef TT_VEL_CH0_ANGLE_FF_H
#define TT_VEL_CH0_ANGLE_FF_H

#include <math.h>
#include <stdint.h>

#ifndef VEL_CTRL_CH0_ANGLE_FF_ENABLE
#define VEL_CTRL_CH0_ANGLE_FF_ENABLE 0u
#endif

#if VEL_CTRL_CH0_ANGLE_FF_ENABLE
/* CH0 bench candidate for +/-1 deg/s. Samples are centered DA estimates in
 * 0.1 mV units, every 0.5 degrees, from the 2026-11-08 I25.2 full-stroke run
 * speed005_P040_I2520_fullstroke_pair90.rx.bin. P was removed before fitting.
 * The forward table starts at 12 degrees to exclude startup samples; the
 * reverse table starts at 10.5 degrees. Both end at 102 degrees. */
static const int16_t tt_ch0_ff_forward[] = {
    -237, -156, -341, -284, -34, 25, -78, -176, -278, -312, 42, 251,
    229, 391, 505, 327, 68, -149, -327, -120, 601, 820, 576, 436,
    185, -146, -393, -430, -214, 94, 735, 660, 233, -8, -76, -248,
    -386, -516, -534, -375, 6, 41, -110, -87, 111, 87, 51, -88,
    -252, -238, 52, 124, 204, 333, 460, 313, 48, -136, -295, -5,
    569, 701, 603, 460, 116, -194, -355, -395, -290, 138, 546, 480,
    161, -64, -268, -436, -467, -548, -533, -198, 38, -23, -137, -125,
    -89, -64, 34, -101, -294, -225, -126, -70, 146, 354, 364, 224,
    49, -197, -302, 26, 267, 561, 604, 411, 59, -235, -306, -405,
    -217, 188, 480, 484, 149, -74, -364, -391, -473, -576, -450, -167,
    -156, -112, -90, -176, -138, -12, 38, -90, -197, -145, -47, 82,
    257, 303, 299, 320, 184, -173, -294, -10, 181, 546, 587, 340,
    71, -77, -258, -389, -197, 165, 346, 419, 234, -110, -266, -225,
    -278, -493, -372, -219, -138, -76, -73, -198, -62, 191, 99, -122,
    -197, -190, -161, 124, 190, 210, 326, 374, 129, -193, -257, -69,
    217,
};

static const int16_t tt_ch0_ff_reverse[] = {
    -540, -432, -260, -25, 65, -242, -214, 60, 100, -19, -174, -283,
    -295, 9, 208, 146, 237, 446, 376, 81, -155, -295, -89, 528,
    782, 570, 358, 214, -64, -357, -441, -342, 150, 637, 586, 125,
    -73, -113, -279, -446, -503, -520, -318, -11, -37, -199, -104, 88,
    97, -4, -108, -310, -274, 12, 102, 183, 366, 444, 363, 156,
    -91, -229, 21, 523, 613, 550, 411, 188, -70, -351, -426, -298,
    223, 558, 424, 128, -113, -249, -344, -415, -518, -491, -141, -29,
    -116, -143, -96, 1, 78, 54, -162, -285, -142, -56, 46, 245,
    406, 440, 323, 194, -157, -189, 131, 404, 565, 651, 459, 115,
    -57, -252, -400, -194, 292, 412, 313, 97, -141, -342, -379, -434,
    -555, -458, -174, -167, -203, -203, -187, -108, 120, 132, -110, -166,
    -119, -184, -84, 122, 272, 316, 319, 205, -107, -125, 110, 196,
    485, 536, 353, 170, 9, -188, -401, -229, 225, 252, 210, 111,
    -235, -397, -385, -459, -490, -327, -257, -288, -265, -233, -220, -68,
    178, 101, -61, -125, -240, -286, 33, 163, 242, 441, 530, 327,
    47, 51, 76, 257,
};

static inline float TT_Ch0AngleFeedforward(float angle, float command, float velocity)
{
    if (!isfinite(angle) || !isfinite(command) || !isfinite(velocity) ||
        angle <= 6.5f || angle >= 105.0f)
        return 0.0f;

    const int forward = command > 0.0f;
    const float speed = fabsf(command);
    const float along_motion = forward ? velocity : -velocity;
    if (speed <= .8f || speed >= 1.2f || along_motion <= .2f)
        return 0.0f;

    const int16_t *samples = forward ? tt_ch0_ff_forward : tt_ch0_ff_reverse;
    const float first_angle = forward ? 12.0f : 10.5f;
    const unsigned last = forward ?
        sizeof(tt_ch0_ff_forward) / sizeof(tt_ch0_ff_forward[0]) - 1u :
        sizeof(tt_ch0_ff_reverse) / sizeof(tt_ch0_ff_reverse[0]) - 1u;
    const float angle_weight = fminf(1.0f, fminf((angle - (first_angle - 4.0f)) / 4.0f,
                                                (105.0f - angle) / 3.0f));
    if (angle_weight <= 0.0f)
        return 0.0f;

    const float index = fminf((float)last, fmaxf(0.0f, (angle - first_angle) * 2.0f));
    const unsigned left = index < (float)last ? (unsigned)index : last - 1u;
    const float volts = (samples[left] + (index - (float)left) *
                         (samples[left + 1u] - samples[left])) * .0001f;
    const float command_weight = fminf(1.0f, fminf((speed - .8f) / .18f, (1.2f - speed) / .18f));
    const float motion_weight = fminf(1.0f, (along_motion - .2f) / .4f);
    return fminf(.085f, fmaxf(-.085f, volts)) * angle_weight * command_weight * motion_weight;
}
#endif

#endif
