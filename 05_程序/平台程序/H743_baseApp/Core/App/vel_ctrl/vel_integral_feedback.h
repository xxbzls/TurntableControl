#ifndef TT_VEL_INTEGRAL_FEEDBACK_H
#define TT_VEL_INTEGRAL_FEEDBACK_H
#include <stdint.h>

/* I feedback area, in degrees, for an asynchronous 25-bit encoder.
 * P/D still use the existing velocity estimator. A repeated sample predicts
 * its old velocity for this tick. The next valid sample reconciles that
 * prediction against actual displacement, including the ORIGINAL IIR boundary:
 *   sum(v*dt) = delta_angle - ((1-alpha)/alpha)*dt*delta(filtered_velocity).
 * This prevents repeat/skip pairs from creating a DC integration error.
 * No extra averaging window or output writer is introduced. */
typedef struct {
    double predicted_area;
    uint32_t position;
    uint16_t sequence;
    float velocity;
    uint8_t ready, corrected;
} TT_IntegralFeedback;

static inline void TT_IntegralFeedbackReset(TT_IntegralFeedback *m)
{
    m->predicted_area=0.0;m->position=0;m->sequence=0;m->velocity=0.0f;
    m->ready=0u;m->corrected=0u;
}

static inline double TT_IntegralFeedbackStep(TT_IntegralFeedback *m,
    uint32_t position,uint16_t sequence,float velocity,float alpha)
{
    uint16_t elapsed=(uint16_t)(sequence-m->sequence);
    const double predicted=(double)velocity*0.001;
    double area=predicted;
    m->corrected=0u;
    if(!m->ready || !(alpha>0.0f && alpha<=1.0f) || elapsed>20u) {
        /* Startup/rejected gap: seed, never apply an old displacement backlog. */
        m->predicted_area=0.0;m->ready=1u;
    } else if(elapsed==0u) {
        /* Keep the old I update during a one-tick wait; no torque pulse at
         * constant velocity. Correct this estimate only after a fresh sample. */
        m->predicted_area+=predicted;
        return predicted;
    } else if(elapsed!=1u || m->predicted_area!=0.0) {
        const uint32_t modulo=(1u<<25);
        const uint32_t delta=(position-m->position)&(modulo-1u);
        const int32_t counts=delta>=(modulo>>1)?(int32_t)delta-(int32_t)modulo:(int32_t)delta;
        const double boundary=(1.0-(double)alpha)/(double)alpha*0.001*
                              ((double)velocity-(double)m->velocity);
        area=(double)counts*(360.0/(double)modulo)-boundary-m->predicted_area;
        m->predicted_area=0.0;m->corrected=1u;
    }
    /* Ordinary consecutive samples retain the legacy I arithmetic exactly. */
    m->position=position;m->sequence=sequence;m->velocity=velocity;
    return area;
}
#endif
