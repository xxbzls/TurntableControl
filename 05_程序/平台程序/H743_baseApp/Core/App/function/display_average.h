#ifndef TT_DISPLAY_AVERAGE_H
#define TT_DISPLAY_AVERAGE_H
#include <stdint.h>
#include <string.h>

/* Output-only filter. No controller includes or reads this state. */
typedef struct {
    int64_t position[10],sum,unwrapped;
    float speed[10];
    double speed_sum;
    uint32_t previous;
    uint16_t sequence;
    uint8_t head,count,initialized;
} TT_DisplayAverage;

static inline void TT_DisplayAverageUpdate(TT_DisplayAverage *s,uint32_t position,
                                           uint16_t sequence,float speed,uint8_t valid)
{
    const uint32_t modulo=1u<<25;
    const uint16_t elapsed=(uint16_t)(sequence-s->sequence);
    position&=modulo-1u;
    if(!s->initialized||!valid||elapsed>1u){memset(s,0,sizeof(*s));s->unwrapped=position;}
    else if(!elapsed)return;
    else{
        int32_t d=(int32_t)((position-s->previous)&(modulo-1u));
        if(d>=(int32_t)(modulo>>1))d-=(int32_t)modulo;
        s->unwrapped+=d;
    }
    s->previous=position;s->sequence=sequence;s->initialized=valid?1u:0u;
    if(s->count==10u){s->sum-=s->position[s->head];s->speed_sum-=s->speed[s->head];}
    else ++s->count;
    s->position[s->head]=s->unwrapped;s->sum+=s->unwrapped;
    s->speed[s->head]=speed;s->speed_sum+=speed;s->head=(uint8_t)((s->head+1u)%10u);
}

/* Single-turn angle, 1e-7 deg/LSB; averaging preserves fractional counts. */
static inline uint32_t TT_DisplayAverageAngle(const TT_DisplayAverage *s)
{
    const int64_t span=(int64_t)(1u<<25)*s->count;
    int64_t value;
    if(!span)return 0u;
    value=s->sum%span;if(value<0)value+=span;
    return (uint32_t)((uint64_t)value*3600000000ull/(uint64_t)span);
}
#endif
