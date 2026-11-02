#include "turntable_binary_app.h"
#include "turntable_wire.h"
#if defined(TT_HOST_TEST)
#include "firmware_test_shim.h"
#else
#include "../fpga_io/fpga_io.h"
#include "../vel_ctrl/vel_ctrl.h"
#include "../pos_ctrl/pos_ctrl.h"
#include "../app_task/app_task.h"
#include "../../Bsp/bsp_usart/bsp_usart.h"
#include "main.h"
#endif
#include <math.h>
#include <string.h>

#define COMMAND_QUEUE_SIZE 8u
#define STOP_SPEED_DPS 0.1f
#define COMMAND_ZERO_DPS 0.0001f
#define STEADY_TIME_MS 50u
typedef struct {
    uint8_t motion_mode,velocity_mode,last_error;
    uint16_t speed_stable_ms;
    uint32_t rejected,debug_sequence;
} AxisState;
static AxisState axis_state[3];
static TT_Parser parser;
static TT_Event queue[COMMAND_QUEUE_SIZE];
static volatile uint8_t queue_read,queue_write,urgent_stop_mask;
static uint8_t debug_enabled,debug_rate,next_debug_axis;
static uint32_t last_feedback_tick,last_debug_tick;
static uint16_t previous_seq[3],freeze_ms[3];
static uint32_t previous_pos[3];
static uint8_t first[3];
static int32_t history[3][1000];
static int64_t displacement[3];
static uint16_t history_index,history_count;
static float instantaneous[3];
static TT_Feedback feedback;
static uint8_t feedback_frame[TT_FEEDBACK_SIZE],debug_frame[TT_DEBUG_AXIS_SIZE];
static const uint8_t bits[3]={25u,24u,25u};

static int controlled(unsigned a){return a==0u||a==2u;}
static void reject_axis(unsigned a,uint8_t reason){
    if(controlled(a)){axis_state[a].last_error=reason;if(axis_state[a].rejected!=0xffffffffu)++axis_state[a].rejected;}
}
static void reject_all(uint8_t reason){reject_axis(0,reason);reject_axis(2,reason);}
static float norm360(float x){x=fmodf(x,360.0f);return x<0?x+360.0f:x;}
static int moving_command(uint8_t op){return op==0x61||op==0x63||op==0x69;}
static int safe_command(uint8_t op){return op==0x62||op==0x65;}
static int axis_stopped(const VelCtrl_Status_t *vc,const PosCtrl_Status_t *pc,uint8_t velocity_mode){
    if(fabsf(vc->vel_dps)>STOP_SPEED_DPS||fabsf(vc->target_ramp)>COMMAND_ZERO_DPS)return 0;
    if(velocity_mode&&fabsf(vc->target_set)>COMMAND_ZERO_DPS)return 0;
    if(!velocity_mode&&pc->active&&(pc->profile_busy||fabsf(pc->err)>POS_CTRL_SETTLE_TOL))return 0;
    return 1;
}
uint8_t Binary_VelocityMode(uint8_t a){return controlled(a)?axis_state[a].velocity_mode:1u;}
void Binary_Init(void){
    unsigned a;TT_ParserInit(&parser);queue_read=queue_write=urgent_stop_mask=0;
    memset(axis_state,0,sizeof(axis_state));
    for(a=0;a<3;++a){axis_state[a].motion_mode=9;axis_state[a].velocity_mode=1;axis_state[a].last_error=FPGA_IO_Ready()?0u:8u;}
    debug_enabled=1;debug_rate=20;next_debug_axis=0;
    last_feedback_tick=last_debug_tick=0;history_index=history_count=0;
    memset(first,1,sizeof(first));memset(previous_seq,0,sizeof(previous_seq));memset(freeze_ms,0,sizeof(freeze_ms));
    memset(history,0,sizeof(history));memset(displacement,0,sizeof(displacement));memset(instantaneous,0,sizeof(instantaneous));
}
/* A stop cancels only queued work belonging to its own axis. It has a separate
 * mailbox so a full regular queue cannot reject a stop or stop the other axis. */
static void cancel_queued_axis(unsigned a){
    uint8_t i;for(i=queue_read;i!=queue_write;i=(uint8_t)((i+1u)%COMMAND_QUEUE_SIZE)){
        if(queue[i].kind==0)queue[i].command[a].opcode=0;
        else if((queue[i].kind==0xd1||queue[i].kind==0xc6||queue[i].kind==0xd3)&&queue[i].axis==a+1u){
            memset(&queue[i],0,sizeof(queue[i]));
        }
    }
}
void Binary_Task(void){
    uint8_t bytes[USART_MAX_SEND_LEN];uint16_t n,i;TT_Event e;
    n=Uart_rxData_get(UART_RS422_1,bytes,sizeof(bytes));
    for(i=0;i<n;++i)if(TT_Feed(&parser,bytes[i],&e)){
        uint32_t mask=__get_PRIMASK();uint8_t next;unsigned a;int work=e.kind!=0;
        __disable_irq();
        if(e.kind==0)for(a=0;a<3;++a){
            if(safe_command(e.command[a].opcode)){
                if(controlled(a)){cancel_queued_axis(a);urgent_stop_mask|=(uint8_t)(1u<<a);}
                e.command[a].opcode=0;
            }else if(e.command[a].opcode)work=1;
        }
        if(work){next=(uint8_t)((queue_write+1u)%COMMAND_QUEUE_SIZE);
            if(next==queue_read){
                if(e.kind==0){for(a=0;a<3;++a)if(e.command[a].opcode)reject_axis(a,5u);}
                else if(e.axis==1||e.axis==3)reject_axis(e.axis-1u,5u);else reject_all(5u);
            }else{queue[queue_write]=e;__DMB();queue_write=next;}
        }
        __DMB();__set_PRIMASK(mask);
    }
}
static uint8_t validate_command(unsigned a,const TT_AxisCommand *c,const VelCtrl_Status_t *vc,const PosCtrl_Status_t *pc){
    const uint8_t op=c->opcode;const float p1=c->p1,p2=c->p2;
    if(op==0||safe_command(op))return 0;
    if(op!=0x64&&!moving_command(op))return 3u;
    if(!FPGA_IO_Ready())return 8u;
    if(op==0x64){
        const FPGA_IO_Enc_t *enc=FPGA_IO_ENC_Data((uint8_t)a);
        if(a==0u&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED)return 10u;
        return enc->online==0||freeze_ms[a]>=100?4u:0u;
    }
    if(!vc->enabled)return 4u;
    if(pc->active&&pc->profile_busy)return 7u;
    if(axis_state[a].motion_mode!=(op==0x69?1u:0u)&&!axis_stopped(vc,pc,axis_state[a].velocity_mode))return 9u;
    if(op==0x61||op==0x63)return p1< -360.f||p1>360.f||p2<.001f||p2>2000.f?2u:0u;
    return p1< -2000.f||p1>2000.f||p2<.001f||p2>100000.f?2u:0u;
}
static void apply_command(unsigned a,const TT_AxisCommand *c,const VelCtrl_Status_t *vc){
    AxisState *s=&axis_state[a];const uint8_t op=c->opcode;
    if(!op)return;
    if(safe_command(op)){VelCtrl_SetTargetAxis((uint8_t)a,0);VelCtrl_EnableAxis((uint8_t)a,0);s->speed_stable_ms=0;}
    else if(op==0x64){
        if(!vc->enabled){
            const float angle=(float)((double)FPGA_IO_ENC_Position((uint8_t)a)*360.0/33554432.0);
            PosCtrl_SetTargetPosAxis((uint8_t)a,angle);VelCtrl_SetTargetAxis((uint8_t)a,0);
            if(VelCtrl_EnableAxis((uint8_t)a,1)){reject_axis(a,a==0&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED?10u:8u);return;}
            s->speed_stable_ms=0;
        }
    }else if(op==0x61||op==0x63){
        const float angle=op==0x63?(float)((double)FPGA_IO_ENC_Position((uint8_t)a)*360.0/33554432.0)+c->p1:c->p1;
        PosCtrl_SetVMaxAxis((uint8_t)a,c->p2);PosCtrl_SetTargetPosAxis((uint8_t)a,norm360(angle));s->velocity_mode=0;s->motion_mode=0;
    }else{
        if(!s->velocity_mode||c->p1!=vc->target_set)s->speed_stable_ms=0;
        VelCtrl_SetAccelerationAxis((uint8_t)a,c->p2);VelCtrl_SetTargetAxis((uint8_t)a,c->p1);s->velocity_mode=1;s->motion_mode=1;
    }
    s->last_error=0;
}
void Binary_BeforeControlAxes(void){
    TT_Event e;VelCtrl_Status_t vc[3];PosCtrl_Status_t pc[3];unsigned a;uint8_t stop=urgent_stop_mask;
    urgent_stop_mask=0;
    for(a=0;a<3;++a)if(controlled(a)&&(stop&(1u<<a))){
        VelCtrl_SetTargetAxis((uint8_t)a,0);VelCtrl_EnableAxis((uint8_t)a,0);axis_state[a].speed_stable_ms=0;axis_state[a].last_error=0;
    }
    if(queue_read==queue_write)return;
    e=queue[queue_read];queue_read=(uint8_t)((queue_read+1u)%COMMAND_QUEUE_SIZE);
    if(e.kind==0xc1){reject_all(6u);return;}
    /* Two debug streams share 115200 with 100Hz base feedback. */
    if(e.kind==0xd2){if(e.enabled>1||e.rate<1||e.rate>30){reject_all(2u);return;}debug_enabled=e.enabled;debug_rate=e.rate;axis_state[0].last_error=axis_state[2].last_error=0;return;}
    if(e.kind==0xd1||e.kind==0xc6||e.kind==0xd3){
        int rc=-1;if(e.axis!=1&&e.axis!=3){reject_all(1u);return;}a=e.axis-1u;
        if(e.kind==0xd1){
            switch(e.selector){case 1:rc=PosCtrl_SetVMaxAxis((uint8_t)a,e.value);break;case 2:rc=PosCtrl_SetAccAxis((uint8_t)a,e.value);break;case 3:rc=PosCtrl_SetDecAxis((uint8_t)a,e.value);break;case 4:rc=PosCtrl_SetJerkAxis((uint8_t)a,e.value);break;case 5:rc=VelCtrl_SetAccelerationAxis((uint8_t)a,e.value);break;default:break;}
        }else{
            if(!isfinite(e.pid[0])||!isfinite(e.pid[1])||!isfinite(e.pid[2])||e.pid[0]<0||e.pid[1]<0||e.pid[2]<0||e.pid[0]>10000||e.pid[1]>10000||e.pid[2]>10000){reject_axis(a,2u);return;}
            if(e.selector==1)rc=PosCtrl_SetPidPAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            else if(e.selector==2)rc=VelCtrl_SetPidAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
        }
        if(rc)reject_axis(a,2u);else axis_state[a].last_error=0;return;
    }
    if(e.kind!=0){reject_all(3u);return;}
    if(e.command[1].opcode&&!safe_command(e.command[1].opcode)){reject_all(1u);return;}
    /* Validate the entire regular frame before changing either controller. */
    {int invalid=0;for(a=0;a<3;++a)if(controlled(a)){
        uint8_t error;VelCtrl_GetStatusAxis((uint8_t)a,&vc[a]);PosCtrl_GetStatusAxis((uint8_t)a,&pc[a]);
        error=validate_command(a,&e.command[a],&vc[a],&pc[a]);if(error){reject_axis(a,error);invalid=1;}
    }if(invalid)return;}
    for(a=0;a<3;++a)
		if(controlled(a))
		apply_command(a,&e.command[a],&vc[a]);
}
void Binary_BeforeControl(uint8_t *mode){if(mode)axis_state[2].velocity_mode=*mode;Binary_BeforeControlAxes();if(mode)*mode=axis_state[2].velocity_mode;}
static int32_t scale(float value){double v=round((double)value*100000.0);if(v>2147483647.0)v=2147483647.0;if(v< -2147483648.0)v= -2147483648.0;return (int32_t)v;}
static void after_control(int legacy_debug){
    uint32_t now=App_Timer1_GetTick();unsigned a;VelCtrl_Status_t vc[3];PosCtrl_Status_t pc[3];
    memset(vc,0,sizeof(vc));memset(pc,0,sizeof(pc));if(history_count<1000)++history_count;
    for(a=0;a<3;++a)if(controlled(a)){
        AxisState *s=&axis_state[a];VelCtrl_GetStatusAxis((uint8_t)a,&vc[a]);PosCtrl_GetStatusAxis((uint8_t)a,&pc[a]);
        if(s->velocity_mode&&s->motion_mode==1u&&vc[a].enabled&&FPGA_IO_Ready()&&fabsf(vc[a].target_set-vc[a].target_ramp)<=COMMAND_ZERO_DPS&&fabsf(vc[a].target_set-vc[a].vel_dps)<=STOP_SPEED_DPS){if(s->speed_stable_ms<STEADY_TIME_MS)++s->speed_stable_ms;}else s->speed_stable_ms=0;
    }
    for(a=0;a<3;++a){
        const FPGA_IO_Enc_t *enc=FPGA_IO_ENC_Data((uint8_t)a);int32_t delta=0;uint32_t modulo=1u<<bits[a];uint16_t ds=(uint16_t)(enc->sample_seq-previous_seq[a]);
        if(first[a]){if(enc->online){first[a]=0;previous_pos[a]=enc->position;previous_seq[a]=enc->sample_seq;}}
        else if(ds){uint32_t d=(enc->position-previous_pos[a])&(modulo-1u);delta=(int32_t)d;if(d>=modulo/2u)delta-=(int32_t)modulo;
            if(ds<=20)instantaneous[a]+=.5f*((float)((double)delta*360000.0/(double)modulo/(double)ds)-instantaneous[a]);else delta=0;
            previous_pos[a]=enc->position;previous_seq[a]=enc->sample_seq;freeze_ms[a]=0;
        }else if(freeze_ms[a]<65535)++freeze_ms[a];
        displacement[a]-=history[a][history_index];history[a][history_index]=delta;displacement[a]+=delta;
        feedback.position[a]=(uint32_t)(((uint64_t)enc->position*36000000ull+(1ull<<(bits[a]-1u)))>>bits[a]);
        feedback.mean_velocity[a]=scale((float)((double)displacement[a]*360000.0/(double)modulo/(double)history_count));
        feedback.auxiliary[a]=controlled(a)?scale(axis_state[a].velocity_mode?vc[a].out_v:pc[a].out_v):0;
        feedback.status[a]=controlled(a)?axis_state[a].motion_mode:9u;
        if(fabsf(controlled(a)?vc[a].vel_dps:instantaneous[a])>.1f)feedback.status[a]|=16;
        if(controlled(a)){
            AxisState *s=&axis_state[a];if(vc[a].enabled)feedback.status[a]|=32;
            if(vc[a].enabled&&((s->velocity_mode&&s->speed_stable_ms>=STEADY_TIME_MS)||(!s->velocity_mode&&pc[a].in_position)))feedback.status[a]|=64;
            if(!vc[a].enabled&&fabsf(vc[a].vel_dps)<=.1f){s->motion_mode=9;feedback.status[a]=(feedback.status[a]&0xf0u)|9u;}
        }
        if(!FPGA_IO_Ready()||!enc->online||freeze_ms[a]>=100||(enc->status&((1u<<4)|(1u<<9)))||(controlled(a)&&vc[a].watchdog))feedback.status[a]|=128;
    }
    history_index=(uint16_t)((history_index+1u)%1000u);
    if(Uart_tx_busy(UART_RS422_1))return;
    if(now-last_feedback_tick>=10u){TT_EncodeFeedback(feedback_frame,&feedback);Uart_send(UART_RS422_1,feedback_frame,sizeof(feedback_frame));last_feedback_tick+=10u;if(now-last_feedback_tick>100)last_feedback_tick=now;return;}
    if(debug_enabled&&now-last_debug_tick>=1000u/(debug_rate*(legacy_debug?1u:2u))){
        TT_Debug d;const FPGA_IO_Enc_t *enc;AxisState *s;uint8_t axis=legacy_debug?2u:next_debug_axis;memset(&d,0,sizeof(d));enc=FPGA_IO_ENC_Data(axis);s=&axis_state[axis];
        d.tick=now;d.sequence=s->debug_sequence++;
        for(a=0;a<3;++a){d.raw_position[a]=FPGA_IO_ENC_Position((uint8_t)a);d.velocity[a]=controlled(a)?vc[a].vel_dps:instantaneous[a];}
        d.target=pc[axis].target;d.command=vc[axis].target_ramp;d.reference_position=pc[axis].ref_pos;d.reference_velocity=pc[axis].ref_vel;d.output=s->velocity_mode?vc[axis].out_v:pc[axis].out_v;
        d.vmax=pc[axis].vmax;d.acc=pc[axis].acc;d.dec=pc[axis].dec;d.jerk=pc[axis].jerk;
        d.zone=pc[axis].zone;d.busy=pc[axis].profile_busy;d.in_position=pc[axis].in_position;d.watchdog=vc[axis].watchdog;d.enabled=vc[axis].enabled;
        d.encoder_status=enc->status;d.encoder_errors=enc->error_count;d.sample_sequence=enc->sample_seq;d.last_error=FPGA_IO_Ready()?s->last_error:8u;d.rejected_low_byte=(uint8_t)s->rejected;
        if(axis==2){TT_EncodeDebug(debug_frame,&d);Uart_send(UART_RS422_1,debug_frame,TT_DEBUG_SIZE);}
        else{TT_EncodeDebugAxis(debug_frame,&d,axis);Uart_send(UART_RS422_1,debug_frame,TT_DEBUG_AXIS_SIZE);}
        next_debug_axis=axis==0?2u:0u;last_debug_tick=now;
    }
}
void Binary_AfterControlAxes(void){after_control(0);}
void Binary_AfterControl(uint8_t mode){axis_state[2].velocity_mode=mode;after_control(1);}
