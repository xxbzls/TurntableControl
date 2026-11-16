#ifndef POS_DIRECT_H
#define POS_DIRECT_H

#include <float.h>
#include <math.h>
#include <string.h>

/* Separate Keil trial target enables this; ordinary targets remain cascaded.
 * All gains below act on DA VOLTS, not the old position-to-speed controller.
 * Continuous linear cascade conversion (not a plant identification):
 * Pdirect = .40*8+.66 = 3.86 V/deg
 * Idirect = .66*8     = 5.28 V/(deg*s)
 * Ddirect = .40       = .40 V/(deg/s)
 * Assumes position D=0, v_error=d(position_error)/dt and no nonlinear limits.
 * The actual sampled/filtering/limited system is NOT algebraically identical.
 */
#ifndef POS_CTRL_CH0_DIRECT_ENABLE
#define POS_CTRL_CH0_DIRECT_ENABLE 0u
#endif
#define POS_DIRECT_DEF_KP 3.86f
#define POS_DIRECT_DEF_KI 5.28f
#define POS_DIRECT_DEF_KD 0.40f
/* Software trial bounds, NOT certified device ratings or validated performance. */
#define POS_DIRECT_OUT_LIMIT_V 1.0f
#define POS_DIRECT_I_LIMIT_V 1.0f
#define POS_DIRECT_DEF_VMAX_DPS 1.0f /* Keep startup default independent of the command cap. */
#define POS_DIRECT_PLAN_VMAX_DPS 50.0f /* User-selected angular command cap, deg/s. */
/* Do not add unrequested headroom above 50 deg/s. This monitors the averaged
 * feedback, so it is not an independent instantaneous hardware speed limit. */
#define POS_DIRECT_SPEED_TRIP_DPS POS_DIRECT_PLAN_VMAX_DPS
#define POS_DIRECT_TRACK_TRIP_DEG 1.0
#define POS_DIRECT_STALL_ERROR_DEG 0.01
#define POS_DIRECT_STALL_PROGRESS_DEG 0.001
#define POS_DIRECT_STALL_MS 2000u

typedef struct {
    float kp, ki, kd;
    float integral, p, d, unclamped, output;
    unsigned char ready, fault;
} PosDirect_State;

static inline void PosDirect_Init(PosDirect_State *s)
{
    memset(s, 0, sizeof(*s));
    s->kp=POS_DIRECT_DEF_KP; s->ki=POS_DIRECT_DEF_KI; s->kd=POS_DIRECT_DEF_KD;
}

static inline void PosDirect_Reset(PosDirect_State *s, float bias)
{
    if(!isfinite(bias)){s->ready=0u;s->integral=s->output=0.0f;return;}
    s->integral=fminf(POS_DIRECT_I_LIMIT_V,fmaxf(-POS_DIRECT_I_LIMIT_V,bias));
    s->p=s->d=0.0f;
    s->unclamped=s->output=s->integral;
    s->ready=1u;
}

static inline int PosDirect_SetPid(PosDirect_State *s,float kp,float ki,float kd)
{
    if(!isfinite(kp)||!isfinite(ki)||!isfinite(kd)||kp<=0.0f||ki<0.0f||kd<0.0f||
       kp>10000.0f||ki>10000.0f||kd>10000.0f)return -1;
    /* Retain load-supporting integral; callers change gains only while disabled. */
    s->kp=kp; s->ki=ki; s->kd=kd;
    return 0;
}

static inline int PosDirect_Fail(PosDirect_State *s)
{
    s->ready=0u;s->fault=1u;s->output=0.0f;
    return -1;
}

/* Fixed 1ms update; velocity_error is reference minus measured filtered speed.
 * No finite difference of position error and no extra output slew limiter.
 * Return failure to the caller, which must disable CH0 and write zero DAC.
 */
static inline int PosDirect_Step(PosDirect_State *s,double position_error,
                                 float velocity_error)
{
    float increment, candidate, raw;
    if(!s->ready||!isfinite(position_error)||!isfinite(velocity_error)||
       fabs(position_error)>POS_DIRECT_TRACK_TRIP_DEG||!isfinite(s->integral))return PosDirect_Fail(s);
    s->p=s->kp*(float)position_error;
    s->d=s->kd*velocity_error;
    increment=s->ki*(float)position_error*0.001f;
    candidate=s->integral+increment;
    if(!(candidate>=-FLT_MAX&&candidate<=FLT_MAX))return PosDirect_Fail(s);
    candidate=fminf(POS_DIRECT_I_LIMIT_V,fmaxf(-POS_DIRECT_I_LIMIT_V,candidate));
    raw=s->p+candidate+s->d;
    if(!(s->p>=-FLT_MAX&&s->p<=FLT_MAX&&s->d>=-FLT_MAX&&s->d<=FLT_MAX&&
         raw>=-FLT_MAX&&raw<=FLT_MAX))return PosDirect_Fail(s);
    /* Freeze only integration driving an already limited output further out.
     * Opposing error may unwind it. No endpoint clear/freeze or bias-recovery. */
    if((raw>POS_DIRECT_OUT_LIMIT_V&&candidate>s->integral)||
       (raw< -POS_DIRECT_OUT_LIMIT_V&&candidate<s->integral)) {
        candidate=s->integral;
        raw=s->p+candidate+s->d;
    }
    s->integral=candidate;
    s->unclamped=raw;
    s->output=fminf(POS_DIRECT_OUT_LIMIT_V,fmaxf(-POS_DIRECT_OUT_LIMIT_V,raw));
    return 0;
}
#endif
