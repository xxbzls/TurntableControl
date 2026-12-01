#ifndef TT_PID_CORE_H
#define TT_PID_CORE_H
#include <float.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#ifndef VEL_CTRL_CH0_PID_CORE
#define VEL_CTRL_CH0_PID_CORE 0u
#endif
#if VEL_CTRL_CH0_PID_CORE != 0u && VEL_CTRL_CH0_PID_CORE != 1u
#error VEL_CTRL_CH0_PID_CORE_must_be_0_or_1
#endif

/* Adapted from the PIDFunction.cpp supplied by the user: trapezoidal I,
 * derivative on measurement, and parameter-transfer tracking. Parallel
 * Kp/Ki/Kd units stay unchanged for the existing serial and Flash interfaces.
 * No manual-output mode or moving-average filter is introduced. */
typedef struct {
    float feedback_last,d_filtered,kp_last,ki_last,kd_last;
    uint8_t ready,fault;
} TT_PIDMemory;

typedef struct {float output,p,i_candidate,d,unclamped;uint8_t recovered;} TT_PIDResult;

static inline int TT_PIDFloatInRange(float value)
{
    /* Host FPUs may retain excess precision beyond the MCU float range. */
    return value >= -FLT_MAX && value <= FLT_MAX;
}

static inline float TT_PIDClamp(float x,float low,float high)
{return x<low?low:x>high?high:x;}

static inline void TT_PIDReset(TT_PIDMemory *m)
{memset(m,0,sizeof(*m));}

/* i and error_last remain owned by the existing per-axis controller. */
static inline int TT_PIDStep(TT_PIDMemory *m,float *i,float *error_last,
    float kp,float ki,float kd,float dt,float target,float feedback,
    float previous_output,float i_limit,float out_limit,uint8_t hold,
    int8_t recovery_direction,float recovery_vps,TT_PIDResult *r)
{
    float error,p,d,di,candidate,raw,accepted;
    const float derivative_tau=0.010f; /* D branch only; D=0 in the first trial. */
    uint8_t changed;
    memset(r,0,sizeof(*r));
    if(!isfinite(kp)||!isfinite(ki)||!isfinite(kd)||kp<0||ki<0||kd<0||
       !isfinite(dt)||dt<=0||!isfinite(target)||!isfinite(feedback)||
       !isfinite(*i)||!isfinite(*error_last)||!isfinite(previous_output)||
       !isfinite(i_limit)||i_limit<0||!isfinite(out_limit)||out_limit<=0||
       !isfinite(recovery_vps)||recovery_vps<0){m->fault=1u;return -1;}
    error=target-feedback;p=kp*error;
    changed=(uint8_t)(m->ready&&(kp!=m->kp_last||ki!=m->ki_last||kd!=m->kd_last));
    if(!m->ready){m->feedback_last=feedback;*error_last=error;m->d_filtered=0;}
    if(kd>0){
        const float derivative=-(feedback-m->feedback_last)/dt;
        m->d_filtered+=dt/(derivative_tau+dt)*(derivative-m->d_filtered);
        d=kd*m->d_filtered;
    }else{m->d_filtered=0;d=0;}
    if(changed&&ki>0){
        /* Track the previous *applied* output, subject to integral/output bounds.
         * Exact continuity is possible only if that output is feasible. */
        candidate=TT_PIDClamp(previous_output,-out_limit,out_limit)-p-d;
    }else{
        di=(hold||ki==0)?0.f:ki*(error+*error_last)*0.5f*dt;
        candidate=ki==0?0.f:*i+di;
        if(!hold&&ki>0&&(float)recovery_direction*(*i)<0){
            candidate+=(float)recovery_direction*recovery_vps*dt;
            if(candidate*(*i)<0)candidate=0;
            r->recovered=1u;
        }
    }
    if(!TT_PIDFloatInRange(error)||!TT_PIDFloatInRange(p)||
       !TT_PIDFloatInRange(d)||!TT_PIDFloatInRange(candidate)){
        m->fault=1u;return -1;
    }
    candidate=TT_PIDClamp(candidate,-i_limit,i_limit);raw=p+candidate+d;
    if(!TT_PIDFloatInRange(raw)){m->fault=1u;return -1;}
    accepted=candidate;
    if(ki>0&&!changed&&((raw>out_limit&&candidate>*i)||(raw< -out_limit&&candidate<*i)))
        accepted=TT_PIDClamp(*i,-i_limit,i_limit);
    r->p=p;r->i_candidate=candidate;r->d=d;r->unclamped=raw;
    const float output=p+accepted+d;
    if(!TT_PIDFloatInRange(output)){m->fault=1u;return -1;}
    r->output=TT_PIDClamp(output,-out_limit,out_limit);
    *i=accepted;*error_last=error;m->feedback_last=feedback;
    m->kp_last=kp;m->ki_last=ki;m->kd_last=kd;m->ready=1u;m->fault=0u;
    return 0;
}
#endif
