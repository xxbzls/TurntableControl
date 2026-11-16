#include "turntable_binary_app.h"
#include "turntable_wire.h"
#include "pid_store.h"
#include "display_average.h"
#include "../vel_ctrl/pid_core.h"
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
#define CAPTURE_HOLD_QUALIFY_MS 10000u
#define CAPTURE_HOLD_ERROR_DEG (0.6 / 3600.0)
typedef struct {
    uint8_t motion_mode,velocity_mode,last_error;
    uint16_t speed_stable_ms;
    uint32_t rejected,debug_sequence,revision;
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
/* Sample at 100Hz even when UART is busy. Bounded queue; never block control. */
static TT_DisplayAverage display_average[2];
static uint8_t display_queue[8][TT_DISPLAY_SIZE],display_tx[TT_DISPLAY_SIZE];
static uint8_t display_head,display_tail,display_sequence,display_enabled;
static uint32_t display_dropped;
static void display_sample(uint32_t now,const VelCtrl_Status_t vc[3]){
    unsigned i;
    for(i=0;i<2u;++i){
        const uint8_t a=i?2u:0u;const FPGA_IO_Enc_t *e=FPGA_IO_ENC_Data(a);
        TT_DisplayAverageUpdate(&display_average[i],e->position,e->sample_seq,vc[a].vel_dps,
            (uint8_t)(e->online&&!(e->status&((1u<<4)|(1u<<9)))));
    }
    if(now%10u==0u){
        const uint8_t next=(uint8_t)((display_head+1u)%8u);TT_Display d;
        memset(&d,0,sizeof(d));d.tick=now;d.sequence=display_sequence++;
        for(i=0;i<2u;++i){
            d.position[i]=TT_DisplayAverageAngle(&display_average[i]);
            d.velocity[i]=display_average[i].count?(float)(display_average[i].speed_sum/display_average[i].count):0.f;
            d.status[i]=feedback.status[i?2u:0u];
        }
        if(next==display_tail){++display_dropped;return;}
        TT_EncodeDisplay(display_queue[display_head],&d);display_head=next;
    }
}
static uint8_t feedback_frame[TT_FEEDBACK_SIZE],debug_frame[TT_DEBUG_AXIS_SIZE];
static const uint8_t bits[3]={25u,24u,25u};
static void reject_axis(unsigned a,uint8_t reason);
static void reject_all(uint8_t reason);
/* One selected-axis, bounded 2.048s capture. Control never waits for export. */
typedef struct {
    uint8_t state,axis,mode,seen_rate_command,seen_enabled,download_pending;
    uint8_t hold_tracking;
    uint16_t head,count,post_left,pending_index;
    uint32_t id,serial,trigger_serial,hold_since;
    TT_Parameters params;
} CaptureState;
static CaptureState capture;
static TT_CaptureSample capture_records[TT_CAPTURE_CAPACITY];
static uint8_t parameter_pending,parameter_frame[TT_PARAM_SIZE],capture_frame[TT_CAPTURE_MAX_FRAME];
static uint32_t last_parameter_tick;
static uint8_t next_parameter_axis;
static volatile uint8_t storage_busy,storage_job,storage_reply_pending;
static uint32_t storage_requested_tick;
static float storage_pid[6];
static TT_StorageStatus storage_reply;
static uint8_t storage_frame[TT_STORAGE_SIZE];
uint8_t Binary_PersistenceActive(void){return storage_job==2u;}

static uint8_t reported_error(unsigned axis){
    if(!FPGA_IO_Ready()||FPGA_IO_Fault())return 8u;
    return axis_state[axis].last_error;
}
static void storage_status(uint8_t result){
    PIDStore_Status status;PIDStore_GetStatus(&status);storage_reply.result=result;
    storage_reply.generation=status.generation;storage_reply.boot_generation=status.boot_generation;storage_reply.saved_mask=status.saved_mask;storage_reply.loaded_mask=status.loaded_mask;
    storage_reply.health=status.health;storage_reply.slot=status.slot;storage_reply.hal_error=status.hal_error;storage_reply.bad_slots=status.bad_slots;storage_reply.busy=storage_busy;
    storage_reply.revision=axis_state[storage_reply.axis].revision;
    memset(storage_reply.pid,0,sizeof(storage_reply.pid));PIDStore_GetSavedAxis(storage_reply.axis,storage_reply.pid);
}
static int storage_outputs_disabled(void){
    unsigned a;for(a=0;a<=2;a+=2){VelCtrl_Status_t v;VelCtrl_Config_t c;
        VelCtrl_GetStatusAxis((uint8_t)a,&v);VelCtrl_GetConfigAxis((uint8_t)a,&c);
        if(v.enabled||c.enable_pending||fabsf(v.vel_dps)>.1f||fabsf(v.out_v)>.0001f)return 0;
    }return 1;
}
static void storage_request(const TT_Event *e){
    unsigned a;VelCtrl_Config_t v;
    if(e->axis!=1&&e->axis!=3){reject_all(1u);return;}a=e->axis-1u;
    if(storage_busy||storage_reply_pending){reject_axis(a,11u);return;}
    memset(&storage_reply,0,sizeof(storage_reply));storage_reply.axis=(uint8_t)a;storage_reply.operation=e->selector;storage_reply.token=e->storage_token;
    if(e->selector>1u){reject_axis(a,2u);return;}
    if(e->selector==0u){storage_status(0);storage_reply_pending=1;return;}
    /* Candidate gains have different units: never overwrite legacy Flash PID. */
    if(PosCtrl_DirectAxis((uint8_t)a)){storage_status(2);storage_reply_pending=1;reject_axis(a,16u);return;}
    if(e->storage_revision!=axis_state[a].revision){storage_status(5);storage_reply_pending=1;return;}
    if(!storage_outputs_disabled()||capture.state==1||capture.state==2||capture.download_pending){storage_status(2);storage_reply_pending=1;return;}
    VelCtrl_GetConfigAxis((uint8_t)a,&v);storage_pid[0]=v.kp;storage_pid[1]=v.ki;storage_pid[2]=v.kd;PosCtrl_GetPidAxis((uint8_t)a,storage_pid+3);
    storage_requested_tick=App_Timer1_GetTick();storage_busy=1;storage_job=1;
    /* Never replay old regular work after the Flash maintenance window. */
    queue_read=queue_write;
}
void Binary_PersistenceTask(void){
    uint8_t bytes[USART_MAX_SEND_LEN];uint32_t mask;unsigned i;int rc;
    if(storage_job!=1u||(uint32_t)(App_Timer1_GetTick()-storage_requested_tick)<2u)return;
    storage_job=2;
    rc=storage_outputs_disabled()?PIDStore_SaveAxis(storage_reply.axis,storage_pid):-1;
    /* Discard partial/queued traffic received while servicing Flash. */
    /* RX FIFO holds up to 20 x 500B; 64 x 300B drains its full capacity. */
    for(i=0;i<64u&&Uart_rxData_get(UART_RS422_1,bytes,sizeof(bytes));++i){}
    TT_ParserInit(&parser);
    mask=__get_PRIMASK();__disable_irq();
    queue_read=queue_write;storage_busy=0;
    storage_status(rc==PID_STORE_OK?0u:rc==PID_STORE_UNCHANGED?1u:rc==PID_STORE_LAYOUT_ERROR?6u:rc==PID_STORE_INVALID?3u:rc<0?2u:4u);
    if(storage_reply.result==4u)reject_axis(storage_reply.axis,14u);else if(storage_reply.result==6u)reject_axis(storage_reply.axis,15u);else axis_state[storage_reply.axis].last_error=0;
    storage_reply_pending=1;
    /* Refresh main-loop progress before removing the Flash watchdog allowance. */
    App_Watchdog_ReportMainProgress();
    storage_job=0;
    __DMB();__set_PRIMASK(mask);
}

static void fill_parameters(unsigned a,TT_Parameters *p){
    VelCtrl_Config_t c;VelCtrl_Status_t v;PosCtrl_Status_t q;float pid[3];
    memset(p,0,sizeof(*p));VelCtrl_GetConfigAxis((uint8_t)a,&c);VelCtrl_GetStatusAxis((uint8_t)a,&v);
    PosCtrl_GetStatusAxis((uint8_t)a,&q);PosCtrl_GetPidAxis((uint8_t)a,pid);
    if(PosCtrl_DirectAxis((uint8_t)a)) {
        PosDirect_State direct;PosCtrl_GetDirectDiagnosticsAxis((uint8_t)a,&direct);
        pid[0]=direct.kp;pid[1]=direct.ki;pid[2]=direct.kd;
    }
    p->axis=(uint8_t)a;p->tick=App_Timer1_GetTick();p->revision=axis_state[a].revision;
    p->value[0]=c.kp;p->value[1]=c.ki;p->value[2]=c.kd;
    p->value[3]=pid[0];p->value[4]=pid[1];p->value[5]=pid[2];
    p->value[6]=c.acceleration;p->value[7]=c.jerk;p->value[8]=c.lpf_alpha;
    p->value[9]=q.vmax;p->value[10]=q.acc;p->value[11]=q.dec;p->value[12]=q.jerk;p->value[13]=c.i_limit;
    p->shape=c.shape;p->enabled=v.enabled;p->last_error=reported_error(a);
    p->capture_state=capture.state;p->capture_count=capture.count;p->capture_id=capture.id;p->capture_axis=capture.state?capture.axis:0xff;
}
static int capture_hold_trigger(uint32_t now,const PosCtrl_Status_t *pos,uint32_t raw_position)
{
    if(axis_state[0].motion_mode!=0u||!pos->active||pos->profile_busy){
        capture.hold_tracking=0;
        return 0;
    }
    const int arrived=pos->in_position&&!(feedback.status[0]&128u);
    if(capture.hold_tracking&&now-capture.hold_since>=CAPTURE_HOLD_QUALIFY_MS){
        const double angle=raw_position*(360.0/POS_CTRL_ENC_MODULO);
        double error=fabs((double)pos->target-angle);
        if(error>180.0)error=360.0-error;
        return !arrived||error>CAPTURE_HOLD_ERROR_DEG;
    }
    if(!arrived)capture.hold_tracking=0;
    else if(!capture.hold_tracking){
        capture.hold_since=now;
        capture.hold_tracking=1;
    }
    return 0;
}
static void capture_sample(uint32_t now,const VelCtrl_Status_t vc[3],const PosCtrl_Status_t pc[3]){
    TT_CaptureSample *r;VelCtrl_Diagnostics_t d;const FPGA_IO_Enc_t *enc;unsigned a=capture.axis;
    if(capture.state!=1&&capture.state!=2)return;
    enc=FPGA_IO_ENC_Data((uint8_t)a);VelCtrl_GetDiagnosticsAxis((uint8_t)a,&d);
    r=&capture_records[capture.head];r->tick=now;r->raw_position=enc->position;r->sample_seq=enc->sample_seq;
    r->flags=(uint16_t)((vc[a].enabled?1:0)|(vc[a].watchdog?2:0)|(axis_state[a].velocity_mode?4:0)|
        (fabsf(d.unclamped)>VEL_CTRL_OUT_V_LIMIT?8:0)|(d.sample_delta?16:0)|
        (!enc->online||(enc->status&((1u<<4)|(1u<<9)))?32:0)|(d.bias_recovery?64:0));
    r->value[0]=d.command_used;r->value[1]=d.raw_velocity;r->value[2]=vc[a].vel_dps;
    r->value[3]=d.p_term;r->value[4]=d.i_candidate;r->value[5]=d.d_term;r->value[6]=d.unclamped;
    /* PID terms use the control coordinate; the final command is the DAC voltage. */
    r->value[7]=FPGA_IO_DAC_Voltage((uint8_t)a,vc[a].out_v);
    r->value[8]=d.command_acceleration;r->value[9]=vc[a].target_set;
    if(PosCtrl_DirectAxis((uint8_t)a)&&!axis_state[a].velocity_mode) {
        PosDirect_State direct;
        PosCtrl_GetDirectDiagnosticsAxis((uint8_t)a,&direct);
        r->flags=(uint16_t)((r->flags&~(8u|64u))|128u|((uint16_t)direct.fault<<8)|
            (fabsf(direct.unclamped)>POS_DIRECT_OUT_LIMIT_V?8u:0u));
        r->value[0]=pc[a].ref_vel;r->value[3]=direct.p;r->value[4]=direct.integral;
        r->value[5]=direct.d;r->value[6]=direct.unclamped;r->value[7]=pc[a].out_v;
        r->value[8]=pc[a].ref_acc;r->value[9]=pc[a].ref_pos;
    } else if((a==0u || POS_CTRL_CH2_SCURVE_CASCADE_ENABLE) && !axis_state[a].velocity_mode) {
        /* bit7=0: bit9 identifies this compiled candidate; bit8 marks the
         * command actually consumed, not the position writer's next request.
         * With bit7=1, bits8..11 retain the separate direct-fault meaning. */
        if(pc[a].terminal_brake_enabled)r->flags|=512u;
        if(d.terminal_brake)r->flags|=256u;
        /* bit11, only when bit7=0: consumed terminal I-setpoint dead zone.
         * Fixed record size and all existing values retain their meanings. */
        if(d.terminal_integral)r->flags|=2048u;
        /* bit12: early unwind consumed, using the existing bounded rate. */
        if(d.terminal_unwind)r->flags|=4096u;
        /* bit15: band-internal I release consumed, not measured motor current. */
        if(d.terminal_release)r->flags|=32768u;
    }
    /* D5 bit10 identifies the CH0 PID core only outside direct-position mode.
     * With bit7 set, bits8..11 remain the direct-mode fault code. */
    if(VEL_CTRL_CH0_PID_CORE && a==0u && !(r->flags&128u))r->flags|=1024u;
    /* Outside direct mode: bit13=I displacement mode, bit14=reconciled this tick.
     * Both bits also apply to rate-mode records; wire size remains unchanged. */
    if(!(r->flags&128u)) {
        if(d.displacement_integral)r->flags|=8192u;
        if(d.displacement_reconciled)r->flags|=16384u;
    }
    capture.head=(uint16_t)((capture.head+1u)%TT_CAPTURE_CAPACITY);if(capture.count<TT_CAPTURE_CAPACITY)++capture.count;++capture.serial;
    if(vc[a].enabled)capture.seen_enabled=1;
    if((capture.seen_enabled&&!vc[a].enabled)||vc[a].watchdog||!FPGA_IO_Ready()||(capture.seen_rate_command&&!axis_state[a].velocity_mode)){capture.state=3;}
    else if(capture.state==2){if(capture.post_left)--capture.post_left;if(!capture.post_left)capture.state=3;}
    else if(vc[a].enabled&&
            ((capture.mode==TT_CAPTURE_RATE_SETTLED&&capture.seen_rate_command&&
              fabsf(vc[a].target_set-vc[a].target_ramp)<=COMMAND_ZERO_DPS&&fabsf(d.command_acceleration)<.001f)||
             (capture.mode==TT_CAPTURE_CH0_HOLD&&capture_hold_trigger(now,&pc[a],r->raw_position)))){
        capture.state=2;capture.post_left=1024;capture.trigger_serial=capture.serial-1u;
        parameter_pending|=(uint8_t)(1u<<a);
    }
    if(capture.state==3)parameter_pending|=(uint8_t)(1u<<a);
}
static int capture_outputs_disabled(void){
    unsigned a;for(a=0;a<=2;a+=2){VelCtrl_Status_t v;VelCtrl_Config_t c;
        VelCtrl_GetStatusAxis((uint8_t)a,&v);VelCtrl_GetConfigAxis((uint8_t)a,&c);
        if(v.enabled||c.enable_pending)return 0;
    }return 1;
}
static void capture_command(const TT_Event *e){
    unsigned a;VelCtrl_Status_t v;
    if(e->axis!=1&&e->axis!=3){reject_all(1u);return;}a=e->axis-1u;
    if(e->selector==0){
        uint32_t id=capture.id+1u;
        if(capture.download_pending){reject_axis(a,11u);return;}
        if(e->capture_mode>TT_CAPTURE_CH0_HOLD||(e->capture_mode==TT_CAPTURE_CH0_HOLD&&a!=0u)){reject_axis(a,2u);return;}
        memset(&capture,0,sizeof(capture));capture.id=id?id:1u;capture.axis=(uint8_t)a;capture.mode=e->capture_mode;
        capture.state=1;capture.trigger_serial=0xffffffffu;
        VelCtrl_GetStatusAxis((uint8_t)a,&v);capture.seen_enabled=v.enabled;
        if(capture.mode!=TT_CAPTURE_CH0_HOLD&&v.enabled&&axis_state[a].motion_mode==1&&
           fabsf(v.target_ramp-v.target_set)>COMMAND_ZERO_DPS)capture.seen_rate_command=1;
        fill_parameters(a,&capture.params);
    }else{
        if(!capture.state||capture.axis!=a||e->capture_id!=capture.id){reject_axis(a,13u);return;}
        if(e->selector==1){capture.state=3;capture.download_pending=0;}
        else if(e->selector==2){
            if(capture.state!=3||e->capture_index>=capture.count){reject_axis(a,11u);return;}
            if(!capture_outputs_disabled()){reject_axis(a,11u);return;}
            capture.pending_index=e->capture_index;capture.download_pending=1;
        }else if(e->selector==3){capture.state=0;capture.download_pending=0;}
        else{reject_axis(a,2u);return;}
    }
    axis_state[a].last_error=0;parameter_pending|=(uint8_t)(1u<<a);
}


static int controlled(unsigned a){return a==0u||a==2u;}
static void reject_axis(unsigned a,uint8_t reason){
    if(controlled(a)){axis_state[a].last_error=reason;if(axis_state[a].rejected!=0xffffffffu)++axis_state[a].rejected;}
}
static void reject_all(uint8_t reason){reject_axis(0,reason);reject_axis(2,reason);}
static float norm360(float x){x=fmodf(x,360.0f);return x<0?x+360.0f:x;}
static int moving_command(uint8_t op){return op==0x61||op==0x63||op==0x69;}
static int safe_command(uint8_t op){return op==0x62||op==0x65;}
static int axis_stopped(unsigned a,const VelCtrl_Status_t *vc,const PosCtrl_Status_t *pc,uint8_t velocity_mode){
    if(fabsf(vc->vel_dps)>STOP_SPEED_DPS||fabsf(vc->target_ramp)>COMMAND_ZERO_DPS)return 0;
    if(velocity_mode&&fabsf(vc->target_set)>COMMAND_ZERO_DPS)return 0;
    if(!velocity_mode&&pc->active&&(pc->profile_busy||fabsf(pc->err)>(a==0u?POS_CTRL_CH0_SETTLE_TOL:POS_CTRL_CH2_SETTLE_TOL)))return 0;
    return 1;
}
uint8_t Binary_VelocityMode(uint8_t a){return controlled(a)?axis_state[a].velocity_mode:1u;}
void Binary_Init(void){
    unsigned a;float boot_pid[6];TT_ParserInit(&parser);queue_read=queue_write=urgent_stop_mask=0;
    storage_busy=storage_job=storage_reply_pending=0;memset(&storage_reply,0,sizeof(storage_reply));PIDStore_Init();
    for(a=0;a<=2;a+=2)if(PIDStore_LoadAxis((uint8_t)a,boot_pid)){
        VelCtrl_SetPidAxis((uint8_t)a,boot_pid[0],boot_pid[1],boot_pid[2]);
        if(!PosCtrl_DirectAxis((uint8_t)a))PosCtrl_SetPidPAxis((uint8_t)a,boot_pid[3],boot_pid[4],boot_pid[5]);
    }
    memset(axis_state,0,sizeof(axis_state));memset(&capture,0,sizeof(capture));
    parameter_pending=5;last_parameter_tick=0;next_parameter_axis=0;
    for(a=0;a<3;++a){axis_state[a].motion_mode=9;axis_state[a].velocity_mode=1;axis_state[a].last_error=FPGA_IO_Ready()?0u:8u;}
    debug_enabled=1;debug_rate=10;next_debug_axis=0;
    memset(display_average,0,sizeof(display_average));display_head=display_tail=display_sequence=display_enabled=0;display_dropped=0;
    last_feedback_tick=last_debug_tick=0;history_index=history_count=0;
    memset(first,1,sizeof(first));memset(previous_seq,0,sizeof(previous_seq));memset(freeze_ms,0,sizeof(freeze_ms));
    memset(history,0,sizeof(history));memset(displacement,0,sizeof(displacement));memset(instantaneous,0,sizeof(instantaneous));
}
/* A stop cancels only queued work belonging to its own axis. It has a separate
 * mailbox so a full regular queue cannot reject a stop or stop the other axis. */
static void cancel_queued_axis(unsigned a){
    uint8_t i;for(i=queue_read;i!=queue_write;i=(uint8_t)((i+1u)%COMMAND_QUEUE_SIZE)){
        if(queue[i].kind==0)queue[i].command[a].opcode=0;
        else if((queue[i].kind==0xd1||queue[i].kind==0xc6||queue[i].kind==0xd3||queue[i].kind==0xd6)&&queue[i].axis==a+1u){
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
    if(!FPGA_IO_Ready()||FPGA_IO_Fault())return 8u;
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    /* Running control may hold the last output. New commands require a usable sample. */
    if(FPGA_IO_ENC_SyncClosedLoop((uint8_t)a)&&
       (!VelCtrl_FeedbackFreshAxis((uint8_t)a)||(op!=0x64&&vc->watchdog)))return 4u;
#endif
    if(op==0x64){
        const FPGA_IO_Enc_t *enc=FPGA_IO_ENC_Data((uint8_t)a);
        if(a==0u&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED)return 10u;
        return enc->online==0||freeze_ms[a]>=100?4u:0u;
    }
    if(!vc->enabled)return 4u;
    if(pc->active&&pc->profile_busy)return 7u;
    /* Feedback may remain parking=9 after enable; compare the actual control mode.
     * A physically quiet, finished position profile may select ZERO velocity even
     * with a residual position error. Nonzero speed still requires settled position.
     * This changes no enable line and does not bypass the busy-profile rejection. */
    if(axis_state[a].velocity_mode!=(op==0x69?1u:0u)&&!axis_stopped(a,vc,pc,axis_state[a].velocity_mode)){
        /* A cascaded axis keeps a small correction command while holding. Permit an
         * explicit zero-rate handover only when both actual and commanded speed
         * are within the existing stopped-speed bound. */
        const int cascade_holds = a==0u ? !POS_CTRL_CH0_MICRO_ENABLE : POS_CTRL_CH2_SCURVE_CASCADE_ENABLE;
        const float quiet_command_limit=cascade_holds?STOP_SPEED_DPS:COMMAND_ZERO_DPS;
        const int quiet_zero=op==0x69&&p1==0.f&&!pc->profile_busy&&
            fabsf(vc->vel_dps)<=STOP_SPEED_DPS&&fabsf(vc->target_ramp)<=quiet_command_limit;
        if(!quiet_zero)return 9u;
    }
    if(op==0x61||op==0x63)return p1< -360.f||p1>360.f||p2<.001f||p2>2000.f||
        (PosCtrl_DirectAxis((uint8_t)a)&&(p2>POS_DIRECT_PLAN_VMAX_DPS||fabsf(vc->out_v)>POS_DIRECT_OUT_LIMIT_V))?2u:0u;
    return p1< -2000.f||p1>2000.f||p2<.001f||p2>100000.f?2u:0u;
}
static void apply_command(unsigned a,const TT_AxisCommand *c,const VelCtrl_Status_t *vc){
    AxisState *s=&axis_state[a];const uint8_t op=c->opcode;
    if(!op)return;
    if(safe_command(op)){VelCtrl_SetTargetAxis((uint8_t)a,0);VelCtrl_EnableAxis((uint8_t)a,0);s->speed_stable_ms=0;}
    else if(op==0x64){
        if(!vc->enabled){
            PosCtrl_ClearDirectFaultAxis((uint8_t)a);
            const float angle=(float)((double)FPGA_IO_ENC_Position((uint8_t)a)*360.0/33554432.0);
            PosCtrl_SetTargetPosAxis((uint8_t)a,angle);VelCtrl_SetTargetAxis((uint8_t)a,0);
            const int rc=VelCtrl_EnableAxis((uint8_t)a,1);
            if(rc){reject_axis(a,rc==VEL_CTRL_ENABLE_FEEDBACK_INVALID?4u:(a==0&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED?10u:8u));return;}
            s->speed_stable_ms=0;
        }
    }else if(op==0x61||op==0x63){
        const int waiting_for_hold=capture.state==1&&capture.axis==a&&capture.mode==TT_CAPTURE_CH0_HOLD;
        if((capture.state==1||capture.state==2)&&capture.axis==a&&!waiting_for_hold)capture.state=3;
        const float angle=op==0x63?(float)((double)FPGA_IO_ENC_Position((uint8_t)a)*360.0/33554432.0)+c->p1:c->p1;
        PosCtrl_SetVMaxAxis((uint8_t)a,c->p2);PosCtrl_SetTargetPosAxis((uint8_t)a,norm360(angle));s->velocity_mode=0;s->motion_mode=0;++s->revision;parameter_pending|=(uint8_t)(1u<<a);
        if(waiting_for_hold){
            capture.hold_tracking=0;
            fill_parameters(a,&capture.params);
        }
    }else{
        if(PosCtrl_DirectAxis((uint8_t)a)&&!s->velocity_mode)
            VelCtrl_SeedIntegratorAxis((uint8_t)a,vc->out_v);
        if(!s->velocity_mode||c->p1!=vc->target_set)s->speed_stable_ms=0;
        VelCtrl_SetAccelerationAxis((uint8_t)a,c->p2);VelCtrl_SetTargetAxis((uint8_t)a,c->p1);s->velocity_mode=1;s->motion_mode=1;
        ++s->revision;parameter_pending|=(uint8_t)(1u<<a);
        if((capture.state==1||capture.state==2)&&capture.axis==a){
            if(capture.mode==TT_CAPTURE_CH0_HOLD){
                capture.hold_tracking=0;
                if(capture.state==2)capture.state=3;
            }
            else if(capture.seen_rate_command)capture.state=3;
            else{capture.seen_rate_command=1;capture.params.value[6]=c->p2;capture.params.revision=s->revision;}
        }
    }
    s->last_error=0;
}
void Binary_BeforeControlAxes(void){
    TT_Event e;VelCtrl_Status_t vc[3];PosCtrl_Status_t pc[3];unsigned a;uint8_t stop=urgent_stop_mask;
    urgent_stop_mask=0;
    for(a=0;a<3;++a)if(controlled(a)&&(stop&(1u<<a))){
        const TT_AxisCommand stop_command={0x62,0.0f,0.0f};
        apply_command(a,&stop_command,0);
    }
    if(queue_read==queue_write)return;
    e=queue[queue_read];queue_read=(uint8_t)((queue_read+1u)%COMMAND_QUEUE_SIZE);
    if(e.kind==0xd4){if(e.selector){reject_all(2u);return;}if(e.axis!=1&&e.axis!=3){reject_all(1u);return;}parameter_pending|=(uint8_t)(1u<<(e.axis-1u));return;}
    if(e.kind==0xd6){storage_request(&e);return;}
    if(storage_busy){reject_all(11u);return;}
    if(e.kind==0xd5){capture_command(&e);return;}
    if(e.kind==0xc1){reject_all(6u);return;}
    /* Two debug streams share 115200 with 100Hz base feedback. */
    if(e.kind==0xd2){if(e.enabled>1||e.rate<1||e.rate>30){reject_all(2u);return;}debug_enabled=e.enabled;debug_rate=e.rate;
        display_enabled=(e.enabled&&e.selector==0xd7u)?1u:0u;
        display_head=display_tail=0;memset(display_average,0,sizeof(display_average));
        axis_state[0].last_error=axis_state[2].last_error=0;return;}
    if(e.kind==0xd1||e.kind==0xc6||e.kind==0xd3){
        int rc=-1;if(e.axis!=1&&e.axis!=3){reject_all(1u);return;}a=e.axis-1u;
        if((capture.state==1||capture.state==2)&&capture.axis==a){reject_axis(a,12u);parameter_pending|=(uint8_t)(1u<<a);return;}
        if(e.kind==0xd1&&(e.selector==6||e.selector==7)){VelCtrl_Status_t v;VelCtrl_GetStatusAxis((uint8_t)a,&v);if(v.enabled){reject_axis(a,11u);return;}}
        if(e.kind==0xd1){
            switch(e.selector){case 1:rc=PosCtrl_SetVMaxAxis((uint8_t)a,e.value);break;case 2:rc=PosCtrl_SetAccAxis((uint8_t)a,e.value);break;case 3:rc=PosCtrl_SetDecAxis((uint8_t)a,e.value);break;case 4:rc=PosCtrl_SetJerkAxis((uint8_t)a,e.value);break;case 5:rc=VelCtrl_SetAccelerationAxis((uint8_t)a,e.value);break;case 6:rc=VelCtrl_SetJerkAxis((uint8_t)a,e.value);break;case 7:if(e.value==0.f||e.value==1.f)rc=VelCtrl_SetShapeAxis((uint8_t)a,(uint8_t)e.value);break;default:break;}
        }else{
            if(!isfinite(e.pid[0])||!isfinite(e.pid[1])||!isfinite(e.pid[2])||e.pid[0]<0||e.pid[1]<0||e.pid[2]<0||e.pid[0]>10000||e.pid[1]>10000||e.pid[2]>10000){reject_axis(a,2u);return;}
            if(PosCtrl_DirectAxis((uint8_t)a)&&e.selector==1u){reject_axis(a,16u);return;}
            if(e.selector==1)rc=PosCtrl_SetPidPAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            else if(e.selector==2)rc=VelCtrl_SetPidAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            else if(e.kind==0xd3&&e.selector==3&&PosCtrl_DirectAxis((uint8_t)a)) {
                VelCtrl_Status_t v;VelCtrl_Config_t c;
                VelCtrl_GetStatusAxis((uint8_t)a,&v);VelCtrl_GetConfigAxis((uint8_t)a,&c);
                if(v.enabled||c.enable_pending){reject_axis(a,11u);return;}
                rc=PosCtrl_SetDirectPidAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            }
        }
        if(rc)reject_axis(a,2u);else{axis_state[a].last_error=0;++axis_state[a].revision;}parameter_pending|=(uint8_t)(1u<<a);return;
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
static int32_t scale(float value){double v;if(!isfinite(value))return 0;v=round((double)value*100000.0);if(v>2147483647.0)v=2147483647.0;if(v< -2147483648.0)v= -2147483648.0;return (int32_t)v;}
static void after_control(int legacy_debug){
    uint32_t now=App_Timer1_GetTick();unsigned a;VelCtrl_Status_t vc[3];PosCtrl_Status_t pc[3];
    memset(vc,0,sizeof(vc));memset(pc,0,sizeof(pc));if(history_count<1000)++history_count;
    for(a=0;a<3;++a)if(controlled(a)){
        AxisState *s=&axis_state[a];VelCtrl_GetStatusAxis((uint8_t)a,&vc[a]);PosCtrl_GetStatusAxis((uint8_t)a,&pc[a]);
        if(pc[a].direct_fault&&s->last_error!=17u)reject_axis(a,17u);
        if(!VelCtrl_FeedbackHeldAxis((uint8_t)a)){
            if(s->velocity_mode&&s->motion_mode==1u&&vc[a].enabled&&FPGA_IO_Ready()&&!FPGA_IO_Fault()&&fabsf(vc[a].target_set-vc[a].target_ramp)<=COMMAND_ZERO_DPS&&fabsf(vc[a].target_set-vc[a].vel_dps)<=STOP_SPEED_DPS){if(s->speed_stable_ms<STEADY_TIME_MS)++s->speed_stable_ms;}else s->speed_stable_ms=0;
        }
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
        feedback.auxiliary[a]=controlled(a)?
            scale(FPGA_IO_DAC_Voltage((uint8_t)a,axis_state[a].velocity_mode?vc[a].out_v:pc[a].out_v)):0;
        feedback.status[a]=controlled(a)?axis_state[a].motion_mode:9u;
        if(fabsf(controlled(a)?vc[a].vel_dps:instantaneous[a])>.1f)feedback.status[a]|=16;
        if(controlled(a)){
            AxisState *s=&axis_state[a];if(vc[a].enabled)feedback.status[a]|=32;
            if(pc[a].direct_fault)feedback.status[a]|=128;
            if(vc[a].enabled&&((s->velocity_mode&&s->speed_stable_ms>=STEADY_TIME_MS)||(!s->velocity_mode&&pc[a].in_position)))feedback.status[a]|=64;
            if(!vc[a].enabled&&fabsf(vc[a].vel_dps)<=.1f){s->motion_mode=9;feedback.status[a]=(feedback.status[a]&0xf0u)|9u;}
        }
        if(!FPGA_IO_Ready()||FPGA_IO_Fault()||!enc->online||freeze_ms[a]>=100||(enc->status&((1u<<4)|(1u<<9)))||(controlled(a)&&vc[a].watchdog))feedback.status[a]|=128;
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
        if(FPGA_IO_ENC_SyncClosedLoop((uint8_t)a)&&!FPGA_IO_ENC_FeedbackValid(enc))feedback.status[a]|=128;
#endif
    }
    if(!legacy_debug&&display_enabled)display_sample(now,vc);
    capture_sample(now,vc,pc);
    history_index=(uint16_t)((history_index+1u)%1000u);
    if(Uart_tx_busy(UART_RS422_1))return;
    if(storage_reply_pending){TT_EncodeStorage(storage_frame,&storage_reply);Uart_send(UART_RS422_1,storage_frame,TT_STORAGE_SIZE);storage_reply_pending=0;return;}
    if(!legacy_debug&&display_tail!=display_head){
        memcpy(display_tx,display_queue[display_tail],TT_DISPLAY_SIZE);
        Uart_send(UART_RS422_1,display_tx,TT_DISPLAY_SIZE);display_tail=(uint8_t)((display_tail+1u)%8u);return;
    }
    if(now-last_feedback_tick>=10u){TT_EncodeFeedback(feedback_frame,&feedback);Uart_send(UART_RS422_1,feedback_frame,sizeof(feedback_frame));last_feedback_tick+=10u;if(now-last_feedback_tick>100)last_feedback_tick=now;return;}
    if(capture.download_pending){
        if(!capture_outputs_disabled()){capture.download_pending=0;reject_axis(capture.axis,11u);parameter_pending|=(uint8_t)(1u<<capture.axis);return;}
        TT_CaptureSample records[TT_CAPTURE_CHUNK_RECORDS];uint8_t n;unsigned length;
        uint16_t index=capture.pending_index,oldest=(uint16_t)((capture.head+TT_CAPTURE_CAPACITY-capture.count)%TT_CAPTURE_CAPACITY);
        uint32_t oldest_serial=capture.serial-capture.count;uint16_t trigger=0xffffu;
        if(capture.trigger_serial!=0xffffffffu&&capture.trigger_serial>=oldest_serial&&capture.trigger_serial<capture.serial)trigger=(uint16_t)(capture.trigger_serial-oldest_serial);
        n=(uint8_t)(((unsigned)capture.count-index)>TT_CAPTURE_CHUNK_RECORDS?TT_CAPTURE_CHUNK_RECORDS:((unsigned)capture.count-index));
        for(a=0;a<n;++a)records[a]=capture_records[(oldest+index+a)%TT_CAPTURE_CAPACITY];
        length=TT_EncodeCapture(capture_frame,&capture.params,capture.id,index,capture.count,trigger,records,n);
        if(length)Uart_send(UART_RS422_1,capture_frame,(uint16_t)length);capture.download_pending=0;return;
    }
    if(parameter_pending||now-last_parameter_tick>=500u){
        TT_Parameters p;uint8_t axis=next_parameter_axis;
        if(parameter_pending&1u)axis=0;else if(parameter_pending&4u)axis=2;
        fill_parameters(axis,&p);TT_EncodeParameters(parameter_frame,&p);Uart_send(UART_RS422_1,parameter_frame,TT_PARAM_SIZE);
        parameter_pending&=(uint8_t)~(1u<<axis);next_parameter_axis=axis==0?2u:0u;last_parameter_tick=now;return;
    }
    if(debug_enabled&&now-last_debug_tick>=1000u/(debug_rate*(legacy_debug?1u:2u))){
        TT_Debug d;const FPGA_IO_Enc_t *enc;AxisState *s;uint8_t axis=legacy_debug?2u:next_debug_axis;memset(&d,0,sizeof(d));enc=FPGA_IO_ENC_Data(axis);s=&axis_state[axis];
        d.tick=now;d.sequence=s->debug_sequence++;
        for(a=0;a<3;++a){d.raw_position[a]=FPGA_IO_ENC_Position((uint8_t)a);d.velocity[a]=controlled(a)?vc[a].vel_dps:instantaneous[a];}
        d.target=pc[axis].target;d.command=vc[axis].target_ramp;d.reference_position=pc[axis].ref_pos;d.reference_velocity=pc[axis].ref_vel;
        d.output=FPGA_IO_DAC_Voltage(axis,s->velocity_mode?vc[axis].out_v:pc[axis].out_v);
        d.vmax=pc[axis].vmax;d.acc=pc[axis].acc;d.dec=pc[axis].dec;d.jerk=pc[axis].jerk;
        d.zone=pc[axis].zone;d.busy=pc[axis].profile_busy;d.in_position=pc[axis].in_position;d.watchdog=vc[axis].watchdog;d.enabled=vc[axis].enabled;
        d.encoder_status=enc->status;d.encoder_errors=enc->error_count;d.sample_sequence=enc->sample_seq;d.last_error=reported_error(axis);d.rejected_low_byte=(uint8_t)s->rejected;
        if(axis==2){TT_EncodeDebug(debug_frame,&d);Uart_send(UART_RS422_1,debug_frame,TT_DEBUG_SIZE);}
        else{TT_EncodeDebugAxis(debug_frame,&d,axis);Uart_send(UART_RS422_1,debug_frame,TT_DEBUG_AXIS_SIZE);}
        next_debug_axis=axis==0?2u:0u;last_debug_tick=now;
    }
}
void Binary_AfterControlAxes(void){after_control(0);}
void Binary_AfterControl(uint8_t mode){axis_state[2].velocity_mode=mode;after_control(1);}
