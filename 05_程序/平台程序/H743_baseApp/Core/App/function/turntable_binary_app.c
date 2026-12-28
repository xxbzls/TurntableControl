#include "turntable_binary_app.h"
#include "turntable_wire.h"
#include "ins_receiver.h"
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
#define STOP_MODE_CHANGE_ERROR_DEG (1.0f / 3600.0f) /* Existing moving-mode handover guard. */
#define COMMAND_ZERO_DPS 0.0001f
#define STEADY_TIME_MS 50u
#define ANGLE_LIMIT_REJECTED 19u
#define ANGLE_LIMIT_FEEDBACK_ERROR 20u
#define ANGLE_LIMIT_MAX_SAMPLE_SPAN 20u
#define ANGLE_LIMIT_RECOVERY_NOISE_COUNTS 8
#define ANGLE_LIMIT_SCALE 100000.0
#define ANGLE_LIMIT_HALF_TURN 18000000
#define ANGLE_LIMIT_STATUS_MS 1000u
#define PROTECTION_TRIPPED 21u
#define DIRECTION_UNMATCHED 22u
#define REVERSE_RUNAWAY_FAULT 26u
#define LOCK_INTERLOCK_FAULT 25u
#define ROLL_HOLD_OWNS_AXIS 23u
#define ROLL_HOLD_STOPPED_ON_FAULT 24u
#ifndef TT_ROLL_HOLD_AXIS
#define TT_ROLL_HOLD_AXIS 2u
#endif
#if TT_ROLL_HOLD_AXIS != 0 && TT_ROLL_HOLD_AXIS != 2
#error TT_ROLL_HOLD_AXIS must be 0 or 2
#endif
#ifndef TT_ROLL_HOLD_SELECTABLE
#define TT_ROLL_HOLD_SELECTABLE 0
#endif
#define ROLL_READY_MS 100u
#define ROLL_READY_SAMPLE_AGE_MS 5u
#define ROLL_NATIVE_STANDSTILL_MS 50u
#define ROLL_NATIVE_STANDSTILL_MAX_GAP 2u
#define ROLL_TIMEOUT_MS 20u
#define ROLL_INS_ANGLE_MAX_DEG 180.0f
#define ROLL_FULL_TURN_DEG 360.0f
#define ROLL_RATE_STEP_DPS 0.002f
#define INS_ATTITUDE_PERIOD_MS 50u
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
#define ROLL_RATE_FEEDBACK_ALPHA 0.5f
#define ROLL_RATE_FEEDBACK_FRESH_MS 4u
#define ROLL_RATE_DEG_TO_RAD 0.0174532925199433f
/* Taper to encoder feedback outside the near-level operating envelope. */
#define ROLL_RATE_FEEDBACK_FULL_DEG 10.0f
#define ROLL_RATE_FEEDBACK_OFF_DEG 20.0f
#ifndef TT_ROLL_HOLD_ATTITUDE_INTEGRAL
#define TT_ROLL_HOLD_ATTITUDE_INTEGRAL 1
#endif
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
#define ROLL_ATTITUDE_KI 0.5f            /* Slow outer-loop bias cancellation (s^-2). */
#define ROLL_ATTITUDE_I_LIMIT_DPS 0.05f  /* Bounded to cover gyro bias + Earth rate safely. */
#define ROLL_ATTITUDE_I_ZONE_DEG 0.25f   /* Near-level zone where bias integration is permitted. */
#define ROLL_ATTITUDE_I_RATE_DPS 0.15f   /* Quasi-static rate gate (prevents transient windup). */
#define ROLL_ATTITUDE_I_DWELL_MS 150u    /* Consecutive quiet ms before engaging bias integration. */
#endif
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
/* Only for stationary-base commissioning: compare the mapped feedback directions. */
#define ROLL_RATE_MISMATCH_DPS 1.0f
#define ROLL_RATE_MISMATCH_MS 50u
#endif
#endif
#if TT_ROLL_HOLD_NEAR_LEVEL_BOOST
#define ROLL_LEVEL_BAND_DEG 0.001f
#define ROLL_LEVEL_BOOST_GAIN 3.0f
#define ROLL_LEVEL_BOOST_OFF_DEG 0.25f
#endif
#if TT_ROLL_HOLD_GYRO_DAMPING
#define ROLL_GYRO_MAX_AGE_MS 4u
#define ROLL_GYRO_GAIN 0.02f
#define ROLL_GYRO_FILTER_ALPHA 0.22f  /* Approximately 40 Hz at 1 kHz. */
#define ROLL_GYRO_DEADBAND_DPS 0.05f
#define ROLL_GYRO_LIMIT_DPS 0.05f
#define ROLL_GYRO_FULL_ANGLE_DEG 0.25f
#define ROLL_GYRO_OFF_ANGLE_DEG 0.50f
#endif
#if defined(TT_HOST_TEST) || TT_INS_RS422_3_RX
#define ROLL_HOLD_SUPPORTED 1
#else
#define ROLL_HOLD_SUPPORTED 0
#endif
#define ROLL_HOLD_TUNING_SUPPORTED (ROLL_HOLD_SUPPORTED&&TT_ROLL_HOLD_FAST_SETTLE&&TT_ROLL_HOLD_NEAR_LEVEL_BOOST)
#define ROLL_HOLD_PREVIEW_SUPPORTED (ROLL_HOLD_TUNING_SUPPORTED&&VEL_CTRL_STABILIZATION_GYRO_FEEDBACK)
#define ROLL_HOLD_ENGAGE_SUPPORTED ROLL_HOLD_PREVIEW_SUPPORTED
#define ROLL_HOLD_USE_PREVIEW (VEL_CTRL_STABILIZATION_GYRO_FEEDBACK&&(TT_ROLL_HOLD_RATE_PREVIEW||ROLL_HOLD_PREVIEW_SUPPORTED))
#if ROLL_HOLD_USE_PREVIEW
#define ROLL_RATE_PREVIEW_TRIAL_MS 12u
#define ROLL_RATE_PREVIEW_FULL_DEG 0.05f
#define ROLL_RATE_PREVIEW_OFF_DEG 0.10f
#endif
#define OVERSHOOT_SETTLE_MS 1000u
#define OVERSHOOT_LIVE_REPORT_MS 500u
#define OVERSHOOT_IDLE_REPORT_MS 1000u
#define PROTECTION_MAX_SAMPLE_SPAN 20u
#define PROTECTION_ACCEL_WINDOW_MS 10u
#define PROTECTION_ACCEL_HISTORY_MS (2u*PROTECTION_ACCEL_WINDOW_MS)
#define PROTECTION_STATUS_MS 1000u
#define DIGITAL_STATUS_MIN_INTERVAL_MS 100u
#define CONTROL_BOARD_STATUS_INS_PERIOD_MS 10u
#define CONTROL_BOARD_STATUS_NET_PERIOD_MS 1000u
#define CONTROL_BOARD_DEFAULT_LIMIT_DEG 25.0
#define ROLL_HOLD_LIMIT_CAGE_SUPPORTED (ROLL_HOLD_SUPPORTED&&TT_ROLL_HOLD_LIMIT_CAGE_ENABLE)
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
#ifndef TT_ROLL_HOLD_LIMIT_CAGE_LIMIT_DEG
#define TT_ROLL_HOLD_LIMIT_CAGE_LIMIT_DEG 25.0f
#endif
#ifndef TT_ROLL_HOLD_LIMIT_CAGE_ZERO_TOL_DEG
#define TT_ROLL_HOLD_LIMIT_CAGE_ZERO_TOL_DEG 1.0f
#endif
#ifndef TT_ROLL_HOLD_LIMIT_CAGE_RECOVER_MS
#define TT_ROLL_HOLD_LIMIT_CAGE_RECOVER_MS 60000u
#endif
#ifndef TT_ROLL_HOLD_LIMIT_CAGE_KP
#define TT_ROLL_HOLD_LIMIT_CAGE_KP 4.0f
#endif
#endif
#define CAPTURE_HOLD_QUALIFY_MS 10000u
#define STORAGE_SECTION_BIT(section) (1u<<((section)-1u))
typedef struct {
    uint8_t motion_mode,velocity_mode,last_error;
    uint16_t speed_stable_ms;
    uint32_t rejected,debug_sequence,revision;
} AxisState;
static AxisState axis_state[3];
static TT_Parser parser;
static TT_Event queue[COMMAND_QUEUE_SIZE];
static volatile uint8_t queue_read,queue_write,urgent_stop_mask;
static volatile uint8_t roll_stop_mask;
static volatile uint8_t digital_status_pending;
static uint32_t last_digital_status_tick;
static uint8_t digital_status_frame[TT_DIGITAL_STATUS_SIZE];
static uint8_t roll_status_mask,roll_report_protocol,stab_pid_status_mask,dir_probe_status_mask;
static uint8_t roll_status_frame[TT_ROLL_HOLD_ENGAGE_STATUS_SIZE];
static uint8_t stab_pid_status_frame[TT_STAB_PID_STATUS_SIZE];
static uint8_t dir_probe_status_frame[TT_DIR_PROBE_STATUS_SIZE];
static TT_DirProbeStatus dir_probe_reply[3];
static float dir_probe_start_ins[3];
static uint8_t dir_probe_start_ins_valid[3];
static uint8_t ins_attitude_frame[TT_INS_ATTITUDE_STATS_STATUS_SIZE];
static uint32_t last_ins_attitude_tick;
static uint8_t platform_100hz_frame[TT_PLATFORM_100HZ_SIZE];
static uint32_t last_platform_100hz_tick;
static uint8_t platform_100hz_counter;
#define PLATFORM_100HZ_PERIOD_MS 10u
static uint8_t control_board_status_frame[TT_CONTROL_BOARD_STATUS_SIZE];
static uint8_t telemetry_packet[TT_TELEMETRY_1K_SIZE+TT_CONTROL_BOARD_STATUS_SIZE];
static uint8_t telemetry_counter;
static uint32_t last_ins_status_tx_tick,last_net_status_tx_tick;
static struct {
    float angle[2];
    float gyro_dps[3];
    uint32_t tick;
    uint32_t rx_frames,checksum_errors,sequence_gaps,duplicates;
    uint8_t status,seen,sequence,have_frame;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    float attitude_rate_dps[2];
    uint8_t attitude_rate_mask;
#endif
} roll_input;
typedef struct {
    float command,previous_angle;
    int32_t attitude_turns;
    uint8_t attitude,state,reason,direction,arming;
    uint16_t rate_limit_tenths,kp_tenths;
    TT_RollHoldTuning tuning;
    uint8_t tuning_rejected,saved_direction,cage_limit_deg;
    uint16_t cage_recover_s;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    float rate_feedback;
    uint32_t rate_tick;
    uint8_t rate_seq,rate_valid;
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
    float attitude_integral;
    uint16_t attitude_quiet_ms;
#endif
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
    uint32_t mismatch_since;
    uint8_t rate_mismatch;
#endif
#endif
#if TT_ROLL_HOLD_GYRO_DAMPING
    float gyro_filtered;
    uint8_t gyro_seq, gyro_valid;
#endif
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    uint8_t cage_active,cage_limit_side;
    uint32_t cage_quiet_ms;
#endif
} RollHold;
static RollHold roll_holds[3];
static uint16_t roll_ready_ms[2];
static uint8_t roll_auto_start_enabled;
static uint8_t roll_auto_suppressed[3];
static uint32_t roll_auto_boot_tick;
static uint8_t roll_auto_boot_ready;
static uint32_t roll_auto_last_try[3];
static uint8_t roll_last_lock_mask;
static uint8_t telemetry_1k_enabled;
static uint8_t telemetry_1k_applied_baud;
#define ROLL_AUTO_BOOT_DELAY_MS 1500u
#define ROLL_AUTO_RETRY_MS 200u
/* 硬件复位按钮（XP12-68 = DIN3，接常闭开关到 XP12-70 GND_5V）：
 * 正常未按时 DIN3=0，按下断开时 DIN3=1；需连续判读 50ms(50次) 才触发，
 * 且开机必须先观测到正常未按态(DIN3=0 持续 50ms)以防断线/未接开关误触发。 */
#define HW_RESET_DIN_BIT        (1u << 3)
#define HW_RESET_DEBOUNCE_MS    50u
static uint8_t hw_reset_high_ms;
static uint8_t hw_reset_low_ms;
static uint8_t hw_reset_latched;
static uint8_t hw_reset_boot_seen_idle;

/* 惯导陀螺输入端可配置二阶滤波器（C5 协议：01=二阶巴特沃斯低通，02=二阶陷波器，Fs=1000Hz）。
 * 采用 Direct Form II Transposed 并带无扰初值装载，支持在线修改频率无阶跃冲击。 */
#define GYRO_FILTER_FS_HZ       1000.0f
#define GYRO_FILTER_LPF_Q       0.70710678f
#define GYRO_FILTER_NOTCH_Q     5.0f
#define GYRO_FILTER_TWO_PI      6.28318530718f
typedef struct {
    float b0,b1,b2,a1,a2;
    float z1,z2;
    uint16_t freq_hz;
    uint8_t enabled,seeded;
} GyroBiquad;
typedef struct {
    GyroBiquad lpf;
    GyroBiquad notch;
} GyroFilterBank;
static GyroFilterBank gyro_filters[3];
static TT_FilterReply filter_replies[COMMAND_QUEUE_SIZE];
static uint8_t filter_reply_read,filter_reply_write;
static uint8_t filter_reply_frame[TT_FILTER_REPLY_SIZE];

static void gyro_biquad_compute(GyroBiquad *f,uint8_t type,uint16_t freq_hz)
{
    const float w0=GYRO_FILTER_TWO_PI*(float)freq_hz/GYRO_FILTER_FS_HZ;
    const float c=cosf(w0),s=sinf(w0);
    const float q=(type==TT_FILTER_NOTCH)?GYRO_FILTER_NOTCH_Q:GYRO_FILTER_LPF_Q;
    const float alpha=s/(2.0f*q);
    const float inv_a0=1.0f/(1.0f+alpha);
    if(type==TT_FILTER_NOTCH){
        f->b0=inv_a0;
        f->b1=(-2.0f*c)*inv_a0;
        f->b2=inv_a0;
    }else{
        const float one_minus_c=1.0f-c;
        f->b0=(0.5f*one_minus_c)*inv_a0;
        f->b1=one_minus_c*inv_a0;
        f->b2=f->b0;
    }
    f->a1=(-2.0f*c)*inv_a0;
    f->a2=(1.0f-alpha)*inv_a0;
    f->freq_hz=freq_hz;
    f->enabled=1u;
    f->seeded=0u;
    f->z1=0.0f;
    f->z2=0.0f;
}

static uint8_t gyro_filter_configure(uint8_t axis,uint8_t type,uint8_t enabled,uint32_t freq_hz)
{
    if(axis!=0u&&axis!=2u)return TT_FILTER_INVALID_AXIS;
    if(type!=TT_FILTER_LPF&&type!=TT_FILTER_NOTCH)return TT_FILTER_INVALID_RANGE;
    GyroBiquad *const f=(type==TT_FILTER_NOTCH)?&gyro_filters[axis].notch:&gyro_filters[axis].lpf;
    if(!enabled){
        f->enabled=0u;
        f->seeded=0u;
        f->z1=0.0f;
        f->z2=0.0f;
        if(freq_hz<=TT_FILTER_ACTIVE_MAX_HZ)f->freq_hz=(uint16_t)freq_hz;
        return TT_FILTER_OK;
    }
    if(freq_hz<1u||freq_hz>TT_FILTER_ACTIVE_MAX_HZ)return TT_FILTER_INVALID_RANGE;
    gyro_biquad_compute(f,type,(uint16_t)freq_hz);
    return TT_FILTER_OK;
}

static void gyro_filter_reset_state(uint8_t axis)
{
    if(axis>=3u)return;
    gyro_filters[axis].lpf.seeded=0u;
    gyro_filters[axis].lpf.z1=gyro_filters[axis].lpf.z2=0.0f;
    gyro_filters[axis].notch.seeded=0u;
    gyro_filters[axis].notch.z1=gyro_filters[axis].notch.z2=0.0f;
}

static float gyro_biquad_step(GyroBiquad *f,float x)
{
    if(!f->enabled)return x;
    if(!f->seeded){
        /* 无扰初始化：稳态直流增益为 1，直接置为平衡态，避免启用/切频瞬间阶跃跳变。 */
        f->z1=(1.0f-f->b0)*x;
        f->z2=(f->b2-f->a2)*x;
        f->seeded=1u;
        return x;
    }
    const float y=f->b0*x+f->z1;
    f->z1=f->b1*x-f->a1*y+f->z2;
    f->z2=f->b2*x-f->a2*y;
    if(!isfinite(y)||!isfinite(f->z1)||!isfinite(f->z2)){
        f->z1=0.0f;f->z2=0.0f;f->seeded=0u;
        return x;
    }
    return y;
}

static float gyro_filter_apply(uint8_t axis,float x)
{
    if(axis>=3u)return x;
    float y=gyro_biquad_step(&gyro_filters[axis].notch,x);
    y=gyro_biquad_step(&gyro_filters[axis].lpf,y);
    return y;
}

static void queue_filter_reply(uint8_t wire_axis,uint16_t request_id,uint8_t result)
{
    const uint8_t next=(uint8_t)((filter_reply_write+1u)%COMMAND_QUEUE_SIZE);
    if(next==filter_reply_read)return;
    TT_FilterReply *const r=&filter_replies[filter_reply_write];
    memset(r,0,sizeof(*r));
    r->axis=wire_axis;
    r->result=result;
    r->request_id=request_id;
    if(wire_axis==1u||wire_axis==3u){
        const GyroFilterBank *const bank=&gyro_filters[wire_axis-1u];
        r->flags=(uint8_t)((bank->lpf.enabled?TT_FILTER_LPF_ENABLED:0u)|
                           (bank->notch.enabled?TT_FILTER_NOTCH_ENABLED:0u));
        r->lpf_freq_hz=bank->lpf.freq_hz;
        r->notch_freq_hz=bank->notch.freq_hz;
    }
    filter_reply_write=next;
}

static int roll_axis_locked(uint8_t axis)
{
    FPGA_IO_DigitalSnapshot_t digital;
    FPGA_IO_GetDigitalSnapshot(&digital);
#ifdef TT_HOST_TEST
    if(!digital.valid)return 0;
#else
    /* 实机故障导向安全：仅在数字量采集有效且对应锁紧位为 1（解锁）时放行。 */
    if(!digital.valid)return 1;
#endif
    if(axis==0u)return (digital.din_filtered&(1u<<1))==0u;
    if(axis==2u)return (digital.din_filtered&(1u<<5))==0u;
    return 0;
}

static float roll_hold_cage_limit_deg(unsigned axis)
{
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    if(axis<3u&&roll_holds[axis].cage_limit_deg>=5u&&roll_holds[axis].cage_limit_deg<=65u)
        return (float)roll_holds[axis].cage_limit_deg;
    return TT_ROLL_HOLD_LIMIT_CAGE_LIMIT_DEG;
#else
    (void)axis;
    return 25.0f;
#endif
}

static uint32_t roll_hold_cage_recover_ms(unsigned axis)
{
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    if(axis<3u&&roll_holds[axis].cage_recover_s>=1u&&roll_holds[axis].cage_recover_s<=600u)
        return (uint32_t)roll_holds[axis].cage_recover_s*1000u;
    return TT_ROLL_HOLD_LIMIT_CAGE_RECOVER_MS;
#else
    (void)axis;
    return 60000u;
#endif
}

static int roll_axis_allowed(unsigned axis)
{
    return (axis==0u||axis==2u)&&(TT_ROLL_HOLD_SELECTABLE||axis==TT_ROLL_HOLD_AXIS);
}

static uint8_t roll_axis_mask(void)
{
    return TT_ROLL_HOLD_SELECTABLE?5u:(uint8_t)(1u<<TT_ROLL_HOLD_AXIS);
}

static int roll_hold_owns_axis(unsigned axis)
{
    return roll_holds[axis].arming||roll_holds[axis].state==TT_ROLL_HOLD_ACTIVE;
}

#if TT_ROLL_HOLD_FAST_SETTLE
typedef struct { float accel,brake,slew; } RollHoldRamp;

static RollHoldRamp roll_hold_ramp(uint8_t axis)
{
#if ROLL_HOLD_TUNING_SUPPORTED
    const TT_RollHoldTuning *const tuning=&roll_holds[axis].tuning;
    if(tuning->accel_tenths){
        const RollHoldRamp ramp={0.1f*(float)tuning->accel_tenths,
                                 0.1f*(float)tuning->brake_tenths,
                                 0.1f*(float)tuning->slew_tenths};
        return ramp;
    }
#endif
    VelCtrl_Config_t config;
    VelCtrl_GetConfigAxis(axis,&config);
    const float accel=fmaxf(0.0f,fminf(TT_ROLL_HOLD_ACCEL_DPS2,config.acceleration));
#if TT_ROLL_HOLD_SPLIT_BRAKE
    const RollHoldRamp ramp={accel,fmaxf(0.0f,fminf(TT_ROLL_HOLD_BRAKE_DPS2,accel)),
                                   fmaxf(0.0f,fminf(TT_ROLL_HOLD_BRAKE_SLEW_DPS2,accel))};
#else
    const RollHoldRamp ramp={accel,accel,accel};
#endif
    return ramp;
}
#endif

#if ROLL_HOLD_USE_PREVIEW
static uint8_t roll_hold_preview_ms(uint8_t axis)
{
    const RollHold *const hold=&roll_holds[axis];
#if ROLL_HOLD_PREVIEW_SUPPORTED
    if(hold->tuning.preview_ms!=PID_STORE_PREVIEW_DEFAULT)return hold->tuning.preview_ms;
#endif
    return TT_ROLL_HOLD_RATE_PREVIEW&&axis==0u&&hold->attitude==TT_ROLL_HOLD_ROLL?
        ROLL_RATE_PREVIEW_TRIAL_MS:0u;
}
#endif

static uint16_t roll_hold_engage_speed_tenths(uint8_t axis)
{
#if ROLL_HOLD_ENGAGE_SUPPORTED
    const uint16_t value=roll_holds[axis].tuning.engage_speed_tenths;
    if(value!=PID_STORE_ENGAGE_SPEED_DEFAULT)return value;
    return TT_ROLL_HOLD_ENGAGE_SPEED_DEFAULT_TENTHS;
#else
    (void)axis;
    return 0u;
#endif
}

#if ROLL_HOLD_TUNING_SUPPORTED
static TT_RollHoldTuning roll_hold_tuning_readback(uint8_t axis)
{
    const RollHoldRamp ramp=roll_hold_ramp(axis);
    const TT_RollHoldTuning tuning={
        .boost_tenths=roll_holds[axis].tuning.boost_tenths,
        .accel_tenths=(uint16_t)(ramp.accel*10.0f+0.5f),
        .brake_tenths=(uint16_t)(ramp.brake*10.0f+0.5f),
        .slew_tenths=(uint16_t)(ramp.slew*10.0f+0.5f),
#if ROLL_HOLD_PREVIEW_SUPPORTED
        .preview_ms=roll_hold_preview_ms(axis),
#endif
#if ROLL_HOLD_ENGAGE_SUPPORTED
        .engage_speed_tenths=roll_hold_engage_speed_tenths(axis),
#endif
    };
    return tuning;
}

static int roll_hold_prepare_tuning(uint8_t axis,const TT_Event *event,TT_RollHoldTuning *result)
{
    const TT_RollHoldTuning *const requested=&event->roll_hold_tuning;
    const TT_RollHoldTuning current=roll_hold_tuning_readback(axis);
    *result=roll_holds[axis].tuning;
    result->boost_tenths=requested->boost_tenths;
#if ROLL_HOLD_PREVIEW_SUPPORTED
    /* Echoing the current value preserves the project's default whenever the axis is remapped. */
    if(event->roll_hold_protocol>=6u&&requested->preview_ms!=current.preview_ms)
        result->preview_ms=requested->preview_ms;
#endif
#if ROLL_HOLD_ENGAGE_SUPPORTED
    if(event->roll_hold_protocol>=7u&&requested->engage_speed_tenths!=current.engage_speed_tenths)
        result->engage_speed_tenths=requested->engage_speed_tenths;
#endif
    if(requested->accel_tenths==current.accel_tenths&&requested->brake_tenths==current.brake_tenths&&
       requested->slew_tenths==current.slew_tenths){
        /* Preserve the existing axis-config dependency and full precision when only gains change. */
        return 1;
    }
    const float maximum=TT_ROLL_HOLD_ACCEL_DPS2*10.0f;
    if(!requested->accel_tenths||!requested->brake_tenths||!requested->slew_tenths||
       requested->accel_tenths>maximum||requested->brake_tenths>maximum||requested->slew_tenths>maximum||
       requested->brake_tenths>2u*requested->slew_tenths)return 0;
    result->accel_tenths=requested->accel_tenths;
    result->brake_tenths=requested->brake_tenths;
    result->slew_tenths=requested->slew_tenths;
    return 1;
}
#endif

#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
/* Convert body rates to attitude rates assuming right-handed ZYX yaw/pitch/roll.
 * Calculate once in the foreground, outside the 1 ms ISR and publication lock. */
static uint8_t roll_project_ins_rates(float roll_deg,float pitch_deg,const float gyro_dps[3],
                                     float rates[2])
{
    if(!gyro_dps||!isfinite(roll_deg)||!isfinite(pitch_deg)||
       !isfinite(gyro_dps[0])||!isfinite(gyro_dps[1])||!isfinite(gyro_dps[2]))return 0u;

    const int use_roll=fabsf(pitch_deg)<ROLL_RATE_FEEDBACK_OFF_DEG;
    const int use_pitch=fabsf(roll_deg)<ROLL_RATE_FEEDBACK_OFF_DEG;
    if(!use_roll&&!use_pitch)return 0u;

    const float roll_rad=roll_deg*ROLL_RATE_DEG_TO_RAD;
    const float sin_roll=sinf(roll_rad),cos_roll=cosf(roll_rad);
    uint8_t mask=0u;
    if(use_roll){
        /* The pitch envelope keeps tan(pitch) away from the Euler singularity. */
        const float heading_rate_component=gyro_dps[1]*sin_roll+gyro_dps[2]*cos_roll;
        rates[TT_ROLL_HOLD_ROLL]=gyro_dps[0]+heading_rate_component*tanf(pitch_deg*ROLL_RATE_DEG_TO_RAD);
        mask|=(uint8_t)(1u<<TT_ROLL_HOLD_ROLL);
    }
    if(use_pitch){
        rates[TT_ROLL_HOLD_PITCH]=gyro_dps[1]*cos_roll-gyro_dps[2]*sin_roll;
        mask|=(uint8_t)(1u<<TT_ROLL_HOLD_PITCH);
    }
    return mask;
}
#endif

void Binary_UpdateInsFrame(float roll_deg,float pitch_deg,const float gyro_dps[3],uint8_t nav_status,
                           uint8_t sequence,uint32_t sample_tick)
{
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    float rates[2]={0.0f,0.0f};
    const uint8_t rate_mask=roll_project_ins_rates(roll_deg,pitch_deg,gyro_dps,rates);
#endif
    const uint32_t mask=__get_PRIMASK();
    __disable_irq();
    roll_input.angle[TT_ROLL_HOLD_ROLL]=roll_deg;
    roll_input.angle[TT_ROLL_HOLD_PITCH]=pitch_deg;
    roll_input.tick=sample_tick;
    roll_input.status=nav_status;
    roll_input.seen=1u;
    roll_input.have_frame=(uint8_t)(gyro_dps!=NULL);
    if(gyro_dps){
        memcpy(roll_input.gyro_dps,gyro_dps,sizeof(roll_input.gyro_dps));
        roll_input.sequence=sequence;
    }
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    memcpy(roll_input.attitude_rate_dps,rates,sizeof(rates));
    roll_input.attitude_rate_mask=rate_mask;
#endif
    __DMB();
    __set_PRIMASK(mask);
}
void Binary_UpdateAttitudeInput(float roll_deg,float pitch_deg,uint8_t nav_status,uint32_t sample_tick)
{
    Binary_UpdateInsFrame(roll_deg,pitch_deg,NULL,nav_status,0u,sample_tick);
}
void Binary_UpdateRollInput(float roll_deg,uint8_t nav_status,uint32_t sample_tick)
{
    Binary_UpdateAttitudeInput(roll_deg,0.0f,nav_status,sample_tick);
}
void Binary_UpdateInsLinkStats(uint32_t frames,uint32_t checksum_errors,
                               uint32_t sequence_gaps,uint32_t duplicates)
{
    const uint32_t mask=__get_PRIMASK();
    __disable_irq();
    roll_input.rx_frames=frames;
    roll_input.checksum_errors=checksum_errors;
    roll_input.sequence_gaps=sequence_gaps;
    roll_input.duplicates=duplicates;
    __DMB();
    __set_PRIMASK(mask);
}
static TT_ZeroReply zero_replies[COMMAND_QUEUE_SIZE];
static volatile uint8_t zero_reply_read,zero_reply_write;
static uint8_t zero_reply_frame[TT_ZERO_REPLY_SIZE];
typedef struct {
    int64_t angle_count,recovery_best_count;
    int32_t lower,upper;
    uint32_t last_count;
    uint16_t last_seq;
    uint8_t flags,alarm,recovery_armed,stale_ticks,tracking_lost,needs_seed,coordinate_error;
} AngleLimit;

static AngleLimit angle_limit[3];
static TT_LimitReply limit_replies[COMMAND_QUEUE_SIZE];
static volatile uint8_t limit_reply_read,limit_reply_write;
static uint8_t limit_reply_frame[TT_LIMIT_REPLY_SIZE];
static uint8_t limit_status_pending,limit_status_next;
static uint32_t limit_status_tick[3];
typedef struct {
    uint32_t threshold[3],trip_value,last_count,last_tick;
    double speed;
    int64_t recent_delta,prior_delta;
    int32_t acceleration_deltas[PROTECTION_ACCEL_HISTORY_MS];
    uint16_t last_seq;
    uint8_t flags,alarm,sample_count,acceleration_head,acceleration_count;
} Protection;

static Protection protection[3];
typedef struct {
    uint32_t origin,last_tick;
    int32_t lowest,highest;
    uint16_t last_seq;
    uint8_t observed,quiet_ms;
} RollStandstill;
static RollStandstill roll_standstill[3];
static TT_ProtectionReply protection_replies[COMMAND_QUEUE_SIZE];
static volatile uint8_t protection_reply_read,protection_reply_write;
static uint8_t protection_reply_frame[TT_PROTECTION_REPLY_SIZE];
static uint8_t protection_status_pending,protection_status_next;
static uint32_t protection_status_tick[3];
static TT_DirectionReply direction_replies[COMMAND_QUEUE_SIZE];
static volatile uint8_t direction_reply_read,direction_reply_write;
static uint8_t direction_reply_frame[TT_DIRECTION_REPLY_SIZE];

typedef struct {
    int64_t travel_count;
    double goal_offset,peak;
    float target;
    uint32_t move_id,last_count,last_tick;
    uint16_t last_seq,settled_ms;
    int8_t direction;
    uint8_t state,sampled;
} Overshoot;

static Overshoot overshoot[3];
static uint8_t overshoot_pending,overshoot_next_axis;
static uint32_t overshoot_report_tick[3];
static uint8_t overshoot_frame[TT_OVERSHOOT_REPORT_SIZE];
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
static PIDStore_AxisSettings storage_settings;
static uint8_t storage_applied_sections[3];
static TT_StorageStatus storage_reply;
static uint8_t storage_frame[TT_STORAGE_SIZE];
uint8_t Binary_PersistenceActive(void){return storage_job==2u;}

static uint8_t reported_error(unsigned axis){
    if(!FPGA_IO_Ready()||FPGA_IO_Fault())return 8u;
    if(angle_limit[axis].tracking_lost||angle_limit[axis].needs_seed||angle_limit[axis].coordinate_error)
        return ANGLE_LIMIT_FEEDBACK_ERROR;
    if(protection[axis].alarm!=TT_PROTECTION_NO_ALARM)return PROTECTION_TRIPPED;
    if((axis==0u||axis==2u)&&!FPGA_IO_DirectionsMatchedAxis((uint8_t)axis))
        return DIRECTION_UNMATCHED;
    if(axis==0u||axis==2u){
        VelCtrl_Status_t vc_err;VelCtrl_GetStatusAxis((uint8_t)axis,&vc_err);
        if(vc_err.reverse_fault)return REVERSE_RUNAWAY_FAULT;
    }
    return axis_state[axis].last_error;
}
static void storage_status(uint8_t result){
    PIDStore_Status status;PIDStore_GetStatus(&status);storage_reply.result=result;
    storage_reply.saved_sections=PIDStore_SavedSections(storage_reply.axis);
    storage_reply.loaded_sections=storage_applied_sections[storage_reply.axis];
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
static uint32_t zero_in_direction(uint32_t offset,uint8_t from,uint8_t to){
    return from==to?offset:(0u-offset)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
}
static int zero_uses_native_biss_count(uint8_t axis){
    return (FPGA_IO_CH0_BISS18_NORMALIZE&&axis==0u)||(FPGA_IO_CH2_BISS18_NORMALIZE&&axis==2u);
}
/* Flash retains the legacy oriented offset from the factory origin. Convert
 * absolute raw counts first, then express the offset in its saved direction. */
static uint32_t zero_for_storage(uint8_t axis,uint32_t offset,uint8_t measurement){
    if(offset&&zero_uses_native_biss_count(axis)){
        const uint32_t origin=axis==2u?FPGA_IO_CH2_ZERO_COUNT:0u;
        const uint32_t control_raw=(zero_in_direction(offset,measurement,1u)+origin)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        const uint32_t legacy_raw=control_raw>>FPGA_IO_BISS_TO_CONTROL_SHIFT;
        const uint32_t legacy_offset=(legacy_raw-origin)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
        return zero_in_direction(legacy_offset,1u,measurement);
    }
    return offset;
}
static int storage_basis_matches(uint8_t axis,uint8_t section,const FPGA_IO_Enc_t *sample,
                                 uint8_t measurement){
    PIDStore_AxisSettings saved={0};
    const uint8_t sections=PIDStore_SavedSections(axis);
    PIDStore_GetAxisSettings(axis,&saved);
    const uint8_t factory_measurement=sample->direction_reversed?(uint8_t)(3u-measurement):measurement;
    const uint8_t saved_measurement=(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_DIRECTIONS))?
        saved.directions.measurement:factory_measurement;
    const uint32_t saved_zero=(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_ZERO))?
        zero_in_direction(saved.mechanical_zero,saved.zero_measurement,saved_measurement):0u;
    const uint32_t current_zero=zero_for_storage(axis,sample->mechanical_zero,measurement);

    /* Enabled limits must be bound to the same reference used after power-up. */
    if(section==PID_STORE_SECTION_LIMITS)
        return !angle_limit[axis].flags||
            (measurement==saved_measurement&&current_zero==saved_zero);
    if(!saved.limit_flags)return 1;
    if(section==PID_STORE_SECTION_ZERO)
        return zero_in_direction(current_zero,measurement,saved_measurement)==saved_zero;
    return measurement==saved_measurement;
}
static void storage_request(const TT_Event *e){
    unsigned a;
    if(e->axis!=1&&e->axis!=3){reject_all(1u);return;}a=e->axis-1u;
    if(storage_busy||storage_reply_pending){reject_axis(a,11u);return;}
    memset(&storage_reply,0,sizeof(storage_reply));storage_reply.axis=(uint8_t)a;storage_reply.operation=e->selector;storage_reply.token=e->storage_token;
    const int extended=e->storage_protocol==2u;
    storage_reply.format=extended?3u:2u;
    if(e->selector>(extended?PID_STORE_SECTION_ROLL_HOLD:PID_STORE_SECTION_DIRECTIONS)){
        reject_axis(a,2u);return;
    }
    if(e->selector==0u){storage_status(0);storage_reply_pending=1;return;}
    /* Candidate gains have different units: never overwrite legacy Flash PID. */
    if(e->selector==PID_STORE_SECTION_PID&&PosCtrl_DirectAxis((uint8_t)a)){
        storage_status(2);storage_reply_pending=1;reject_axis(a,16u);return;
    }
    if(e->storage_revision!=axis_state[a].revision){storage_status(5);storage_reply_pending=1;return;}
    if(!storage_outputs_disabled()||capture.state==1||capture.state==2||capture.download_pending){storage_status(2);storage_reply_pending=1;return;}
    if(e->selector==PID_STORE_SECTION_PID){
        VelCtrl_Config_t v;
        VelCtrl_GetConfigAxis((uint8_t)a,&v);
        storage_pid[0]=v.kp;storage_pid[1]=v.ki;storage_pid[2]=v.kd;
        PosCtrl_GetPidAxis((uint8_t)a,storage_pid+3);
    }else if(e->selector==PID_STORE_SECTION_PROTECTION){
        memcpy(storage_settings.protection_threshold,protection[a].threshold,sizeof(storage_settings.protection_threshold));
        storage_settings.protection_flags=protection[a].flags;
    }else if(e->selector==PID_STORE_SECTION_ROLL_HOLD){
#if ROLL_HOLD_TUNING_SUPPORTED
        const TT_RollHoldTuning tuning=roll_hold_tuning_readback((uint8_t)a);
        float skp=0.0f,ski=0.0f,skd=0.0f;uint8_t scustom=0u;
        VelCtrl_GetStabilizationPidAxis((uint8_t)a,&skp,&ski,&skd,&scustom);
        storage_settings.roll_hold_tuning=(PIDStore_RollHoldTuning){
            .rate_limit_tenths=roll_holds[a].rate_limit_tenths,
            .kp_tenths=roll_holds[a].kp_tenths,
            .near_boost_tenths=tuning.boost_tenths,
            .accel_tenths=tuning.accel_tenths,
            .brake_tenths=tuning.brake_tenths,
            .brake_slew_tenths=tuning.slew_tenths,
#if ROLL_HOLD_PREVIEW_SUPPORTED
            .preview_ms=tuning.preview_ms,
            .saved_direction=roll_holds[a].direction?roll_holds[a].direction:roll_holds[a].saved_direction,
#else
            .preview_ms=PID_STORE_PREVIEW_DEFAULT,
            .saved_direction=roll_holds[a].direction?roll_holds[a].direction:roll_holds[a].saved_direction,
#endif
#if ROLL_HOLD_ENGAGE_SUPPORTED
            .engage_speed_tenths=tuning.engage_speed_tenths,
#else
            .engage_speed_tenths=PID_STORE_ENGAGE_SPEED_DEFAULT,
#endif
            .stab_vel_kp=scustom?skp:0.0f,
            .stab_vel_ki=scustom?ski:0.0f,
            .cage_limit_deg=roll_holds[a].cage_limit_deg,
            .cage_recover_s=roll_holds[a].cage_recover_s,
            .auto_start=roll_auto_start_enabled,
            .gyro_lpf_hz=gyro_filters[a].lpf.enabled?gyro_filters[a].lpf.freq_hz:0u,
            .gyro_notch_hz=gyro_filters[a].notch.enabled?gyro_filters[a].notch.freq_hz:0u,
        };
#else
        storage_status(3u);storage_reply_pending=1;return;
#endif
    }else{
        const AngleLimit *const limit=&angle_limit[a];
        const uint8_t measurement=FPGA_IO_DirectionAxis((uint8_t)a,1u);
        const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data((uint8_t)a);
        const int enabled_limits=e->selector==PID_STORE_SECTION_LIMITS&&limit->flags;
        if(!FPGA_IO_Ready()||FPGA_IO_Fault()||
           (e->selector==PID_STORE_SECTION_DIRECTIONS&&!FPGA_IO_DirectionsMatchedAxis((uint8_t)a))||
           (e->selector==PID_STORE_SECTION_ZERO&&limit->coordinate_error)||
           (enabled_limits&&(limit->tracking_lost||limit->needs_seed||limit->coordinate_error||limit->stale_ticks))){
            storage_status(3);storage_reply_pending=1;return;
        }
        if(!storage_basis_matches((uint8_t)a,e->selector,sample,measurement)){
            storage_status(7);storage_reply_pending=1;return;
        }
        storage_settings.directions.da=FPGA_IO_DirectionAxis((uint8_t)a,0u);
        storage_settings.directions.measurement=measurement;
        storage_settings.mechanical_zero=zero_for_storage((uint8_t)a,sample->mechanical_zero,measurement);
        storage_settings.zero_measurement=measurement;
        storage_settings.lower=limit->lower;
        storage_settings.upper=limit->upper;
        storage_settings.limit_flags=limit->flags;
        storage_settings.limit_zero=limit->flags?storage_settings.mechanical_zero:0u;
        storage_settings.limit_measurement=limit->flags?measurement:0u;
    }
    storage_requested_tick=App_Timer1_GetTick();storage_busy=1;storage_job=1;
    /* Never replay old regular work after the Flash maintenance window. */
    queue_read=queue_write;
}
void Binary_PersistenceTask(void){
    uint8_t bytes[USART_MAX_SEND_LEN];uint32_t mask;unsigned i;int rc;
    if(storage_job!=1u||(uint32_t)(App_Timer1_GetTick()-storage_requested_tick)<2u)return;
    storage_job=2;
    rc=storage_outputs_disabled()?
        PIDStore_SaveSection(storage_reply.axis,storage_reply.operation,storage_pid,&storage_settings):-1;
    if(storage_reply.operation==PID_STORE_SECTION_ROLL_HOLD&&(rc==PID_STORE_OK||rc==PID_STORE_UNCHANGED)&&
       storage_outputs_disabled()){
        const uint8_t other=storage_reply.axis==0u?2u:0u;
        PIDStore_AxisSettings other_settings;
        if((PIDStore_SavedSections(other)&STORAGE_SECTION_BIT(PID_STORE_SECTION_ROLL_HOLD))&&
           PIDStore_GetAxisSettings(other,&other_settings)&&
           other_settings.roll_hold_tuning.auto_start!=roll_auto_start_enabled){
            other_settings.roll_hold_tuning.auto_start=roll_auto_start_enabled;
            (void)PIDStore_SaveSection(other,PID_STORE_SECTION_ROLL_HOLD,storage_pid,&other_settings);
        }
    }
    /* Discard partial/queued traffic received while servicing Flash. */
    /* RX FIFO holds up to 20 x 500B; 64 x 300B drains its full capacity. */
    for(i=0;i<64u&&Uart_rxData_get(UART_DEBUG_PORT,bytes,sizeof(bytes));++i){}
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
        return !arrived||error>POS_CTRL_ARRIVAL_TOL_DEG;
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
    float command_acceleration=0.f;
    if(capture.state!=1&&capture.state!=2)return;
    enc=FPGA_IO_ENC_Data((uint8_t)a);
    r=&capture_records[capture.head];r->tick=now;r->raw_position=enc->position;r->sample_seq=enc->sample_seq;
    if(capture.mode==TT_CAPTURE_INS){
        const RollHold *const hold=&roll_holds[a];
        /* High byte is the INS sequence. Repeated sequence means the same INS frame. */
        r->flags=(uint16_t)(((uint16_t)roll_input.sequence<<8)|(roll_input.status&7u)|
            (roll_input.have_frame?8u:0u)|(hold->state==TT_ROLL_HOLD_ACTIVE?16u:0u)|
            (vc[a].enabled?32u:0u)|(hold->attitude==TT_ROLL_HOLD_PITCH?64u:0u));
        r->value[0]=roll_input.have_frame?roll_input.angle[TT_ROLL_HOLD_ROLL]:0.f;
        r->value[1]=roll_input.have_frame?roll_input.angle[TT_ROLL_HOLD_PITCH]:0.f;
        for(unsigned i=0;i<3u;++i)r->value[2+i]=roll_input.have_frame?roll_input.gyro_dps[i]:0.f;
        r->value[5]=hold->command;
        r->value[6]=vc[a].vel_dps;
        r->value[7]=FPGA_IO_DAC_Voltage((uint8_t)a,vc[a].out_v);
        r->value[8]=vc[a].target_ramp;
        r->value[9]=roll_input.have_frame?(float)(now-roll_input.tick):0.f;
    }else{
        VelCtrl_GetDiagnosticsAxis((uint8_t)a,&d);
        command_acceleration=d.command_acceleration;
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
    }
    capture.head=(uint16_t)((capture.head+1u)%TT_CAPTURE_CAPACITY);if(capture.count<TT_CAPTURE_CAPACITY)++capture.count;++capture.serial;
    if(vc[a].enabled)capture.seen_enabled=1;
    if((capture.seen_enabled&&!vc[a].enabled)||vc[a].watchdog||!FPGA_IO_Ready()||(capture.seen_rate_command&&!axis_state[a].velocity_mode)){capture.state=3;}
    else if(capture.state==2){if(capture.post_left)--capture.post_left;if(!capture.post_left)capture.state=3;}
    else if(vc[a].enabled&&
            ((capture.mode==TT_CAPTURE_RATE_SETTLED&&capture.seen_rate_command&&
              fabsf(vc[a].target_set-vc[a].target_ramp)<=COMMAND_ZERO_DPS&&fabsf(command_acceleration)<.001f)||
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
        if(e->capture_mode>TT_CAPTURE_INS||(e->capture_mode==TT_CAPTURE_CH0_HOLD&&a!=0u)){reject_axis(a,2u);return;}
        memset(&capture,0,sizeof(capture));capture.id=id?id:1u;capture.axis=(uint8_t)a;capture.mode=e->capture_mode;
        capture.state=1;capture.trigger_serial=0xffffffffu;
        VelCtrl_GetStatusAxis((uint8_t)a,&v);capture.seen_enabled=v.enabled;
        if(capture.mode<=TT_CAPTURE_RATE_SETTLED&&v.enabled&&axis_state[a].motion_mode==1&&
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
static int axis_stopped(const VelCtrl_Status_t *vc,const PosCtrl_Status_t *pc,uint8_t velocity_mode){
    if(fabsf(vc->vel_dps)>STOP_SPEED_DPS||fabsf(vc->target_ramp)>COMMAND_ZERO_DPS)return 0;
    if(velocity_mode&&fabsf(vc->target_set)>COMMAND_ZERO_DPS)return 0;
    if(!velocity_mode&&pc->active&&(pc->profile_busy||fabsf(pc->err)>STOP_MODE_CHANGE_ERROR_DEG))return 0;
    return 1;
}
uint8_t Binary_VelocityMode(uint8_t a){return controlled(a)?axis_state[a].velocity_mode:1u;}
#if TT_BINARY_PROTOCOL
static int restore_boot_directions(uint8_t axis,PIDStore_Directions saved_directions){
    if(!FPGA_IO_DirectionsMatchedAxis(axis))return 0;
    const uint8_t da=FPGA_IO_DirectionAxis(axis,0u);
    const uint8_t measurement=FPGA_IO_DirectionAxis(axis,1u);
    /* FPGA and controller initialization completed, but TIM1 has not started.
     * The stored pair must still match the polarity of this calibration. */
    if(saved_directions.da==da&&saved_directions.measurement==measurement)return 1;
    if(saved_directions.da==da||saved_directions.measurement==measurement||
       !FPGA_IO_SetDirectionAxis(axis,0u,saved_directions.da))return 0;
    if(FPGA_IO_SetDirectionAxis(axis,1u,saved_directions.measurement))return 1;
    (void)FPGA_IO_SetDirectionAxis(axis,0u,da);
    return 0;
}
static void load_boot_axis_settings(uint8_t axis){
    PIDStore_AxisSettings saved_settings;
    if(!PIDStore_GetAxisSettings(axis,&saved_settings))return;
    const uint8_t sections=PIDStore_SavedSections(axis);
    uint8_t *const applied=&storage_applied_sections[axis];
    AngleLimit *const limit=&angle_limit[axis];
#if ROLL_HOLD_TUNING_SUPPORTED
    if(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_ROLL_HOLD)){
        const PIDStore_RollHoldTuning *const saved=&saved_settings.roll_hold_tuning;
        RollHold *const hold=&roll_holds[axis];
        hold->rate_limit_tenths=saved->rate_limit_tenths;
        hold->kp_tenths=saved->kp_tenths;
        hold->tuning=(TT_RollHoldTuning){
            .boost_tenths=saved->near_boost_tenths,
            .accel_tenths=saved->accel_tenths,
            .brake_tenths=saved->brake_tenths,
            .slew_tenths=saved->brake_slew_tenths,
            .preview_ms=saved->preview_ms,
            .engage_speed_tenths=saved->engage_speed_tenths,
        };
        if(saved->saved_direction==1u||saved->saved_direction==2u)
            roll_holds[axis].saved_direction=saved->saved_direction;
        if(saved->cage_limit_deg>=5u&&saved->cage_limit_deg<=65u)
            roll_holds[axis].cage_limit_deg=saved->cage_limit_deg;
        if(saved->cage_recover_s>=1u&&saved->cage_recover_s<=600u)
            roll_holds[axis].cage_recover_s=saved->cage_recover_s;
        if(saved->auto_start)
            roll_auto_start_enabled=1u;
        if(saved->stab_vel_kp>0.0f||saved->stab_vel_ki>0.0f)
            (void)VelCtrl_SetStabilizationPidAxis(axis,saved->stab_vel_kp,saved->stab_vel_ki,0.0f);
        if(saved->gyro_lpf_hz>=1u&&saved->gyro_lpf_hz<=TT_FILTER_ACTIVE_MAX_HZ)
            (void)gyro_filter_configure(axis,TT_FILTER_LPF,1u,saved->gyro_lpf_hz);
        if(saved->gyro_notch_hz>=1u&&saved->gyro_notch_hz<=TT_FILTER_ACTIVE_MAX_HZ)
            (void)gyro_filter_configure(axis,TT_FILTER_NOTCH,1u,saved->gyro_notch_hz);
        *applied|=STORAGE_SECTION_BIT(PID_STORE_SECTION_ROLL_HOLD);
    }
#endif
    if(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_PROTECTION)){
        Protection *const guard=&protection[axis];
        memcpy(guard->threshold,saved_settings.protection_threshold,sizeof(guard->threshold));
        guard->flags=saved_settings.protection_flags;
        *applied|=STORAGE_SECTION_BIT(PID_STORE_SECTION_PROTECTION);
    }
    if(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_LIMITS)){
        limit->flags=saved_settings.limit_flags;
        limit->lower=saved_settings.lower;limit->upper=saved_settings.upper;
    }
    if(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_DIRECTIONS)){
        if(!restore_boot_directions(axis,saved_settings.directions)){
            limit->coordinate_error=1u;
            return;
        }
        *applied|=STORAGE_SECTION_BIT(PID_STORE_SECTION_DIRECTIONS);
    }
    const uint8_t measurement=FPGA_IO_DirectionAxis(axis,1u);
    uint32_t offset=0u;
    if(sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_ZERO)){
        offset=zero_in_direction(saved_settings.mechanical_zero,saved_settings.zero_measurement,measurement);
        uint32_t control_offset=offset;
        if(offset&&zero_uses_native_biss_count(axis)){
            const uint32_t origin=axis==2u?FPGA_IO_CH2_ZERO_COUNT:0u;
            const uint32_t raw=(zero_in_direction(offset,measurement,1u)+origin)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
            if(raw>FPGA_IO_BISS_POSITION_MASK){
                limit->coordinate_error=1u;
                return;
            }
            const uint32_t positive_offset=((raw<<FPGA_IO_BISS_TO_CONTROL_SHIFT)-origin)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
            control_offset=zero_in_direction(positive_offset,1u,measurement);
        }
        if(!FPGA_IO_ENC_RestoreMechanicalZero(axis,control_offset)){
            limit->coordinate_error=1u;
            return;
        }
        *applied|=STORAGE_SECTION_BIT(PID_STORE_SECTION_ZERO);
    }
    if(limit->flags&&(saved_settings.limit_measurement!=measurement||saved_settings.limit_zero!=offset)){
        limit->coordinate_error=1u;
        return;
    }
    *applied|=sections&STORAGE_SECTION_BIT(PID_STORE_SECTION_LIMITS);
    limit->needs_seed=limit->flags!=0u;
}
#endif
void Binary_Init(void){
    unsigned a;float boot_pid[6];TT_ParserInit(&parser);queue_read=queue_write=urgent_stop_mask=0;
    zero_reply_read=zero_reply_write=0u;
    digital_status_pending=0u;
    last_digital_status_tick=App_Timer1_GetTick()-DIGITAL_STATUS_MIN_INTERVAL_MS;
    limit_reply_read=limit_reply_write=0u;
    memset(angle_limit,0,sizeof(angle_limit));
    memset(limit_status_tick,0,sizeof(limit_status_tick));
    limit_status_pending=5u;limit_status_next=0u;
    protection_reply_read=protection_reply_write=0u;
    direction_reply_read=direction_reply_write=0u;
    memset(overshoot,0,sizeof(overshoot));
    memset(overshoot_report_tick,0,sizeof(overshoot_report_tick));
    overshoot_pending=5u;overshoot_next_axis=0u;
    memset(protection,0,sizeof(protection));
    memset(roll_standstill,0,sizeof(roll_standstill));
    memset(protection_status_tick,0,sizeof(protection_status_tick));
    protection_status_pending=5u;protection_status_next=0u;
    storage_busy=storage_job=storage_reply_pending=0;memset(&storage_reply,0,sizeof(storage_reply));PIDStore_Init();
    memset(storage_applied_sections,0,sizeof(storage_applied_sections));
    memset(&roll_input,0,sizeof(roll_input));memset(roll_holds,0,sizeof(roll_holds));
    memset(roll_ready_ms,0,sizeof(roll_ready_ms));
    roll_auto_start_enabled=0u;
    memset(roll_auto_suppressed,0,sizeof(roll_auto_suppressed));
    memset(roll_auto_last_try,0,sizeof(roll_auto_last_try));
    roll_auto_boot_tick=App_Timer1_GetTick();
    roll_auto_boot_ready=0u;
    hw_reset_high_ms=0u;
    hw_reset_low_ms=0u;
    hw_reset_latched=0u;
    hw_reset_boot_seen_idle=0u;
    memset(gyro_filters,0,sizeof(gyro_filters));
    filter_reply_read=filter_reply_write=0u;
    roll_last_lock_mask=0xffu;
    telemetry_1k_enabled=0u;
    telemetry_1k_applied_baud=0u;
    for(a=0u;a<=2u;a+=2u){
        roll_holds[a].rate_limit_tenths=TT_ROLL_HOLD_RATE_DEFAULT_TENTHS;
        roll_holds[a].kp_tenths=TT_ROLL_HOLD_KP_DEFAULT_TENTHS;
#if TT_ROLL_HOLD_NEAR_LEVEL_BOOST
        roll_holds[a].tuning.boost_tenths=(uint16_t)(ROLL_LEVEL_BOOST_GAIN*10.0f+0.5f);
#endif
        roll_holds[a].tuning.preview_ms=PID_STORE_PREVIEW_DEFAULT;
        roll_holds[a].tuning.engage_speed_tenths=PID_STORE_ENGAGE_SPEED_DEFAULT;
#if TT_BINARY_PROTOCOL
        load_boot_axis_settings((uint8_t)a);
#endif
        if(PIDStore_LoadAxis((uint8_t)a,boot_pid)){
            VelCtrl_SetPidAxis((uint8_t)a,boot_pid[0],boot_pid[1],boot_pid[2]);
            if(!PosCtrl_DirectAxis((uint8_t)a))PosCtrl_SetPidPAxis((uint8_t)a,boot_pid[3],boot_pid[4],boot_pid[5]);
            storage_applied_sections[a]|=STORAGE_SECTION_BIT(PID_STORE_SECTION_PID);
        }
    }
    memset(axis_state,0,sizeof(axis_state));memset(&capture,0,sizeof(capture));
    parameter_pending=5;last_parameter_tick=0;next_parameter_axis=0;
    if(TT_ROLL_HOLD_SELECTABLE)roll_holds[2].attitude=TT_ROLL_HOLD_PITCH;
    roll_stop_mask=roll_status_mask=0u;
    stab_pid_status_mask=0u;
    dir_probe_status_mask=0u;
    memset(dir_probe_reply,0,sizeof(dir_probe_reply));
    memset(dir_probe_start_ins,0,sizeof(dir_probe_start_ins));
    memset(dir_probe_start_ins_valid,0,sizeof(dir_probe_start_ins_valid));
    roll_report_protocol=1u;
    last_ins_attitude_tick=0u;
    last_platform_100hz_tick=0u;
    platform_100hz_counter=0u;
    last_ins_status_tx_tick=0u;
    last_net_status_tx_tick=0u;
    for(a=0;a<3;++a){axis_state[a].motion_mode=9;axis_state[a].velocity_mode=1;axis_state[a].last_error=FPGA_IO_Ready()?0u:8u;}
    debug_enabled=1;debug_rate=10;next_debug_axis=0;
    memset(display_average,0,sizeof(display_average));display_head=display_tail=display_sequence=display_enabled=0;display_dropped=0;
    last_feedback_tick=last_debug_tick=0;history_index=history_count=0;
    memset(first,1,sizeof(first));memset(previous_seq,0,sizeof(previous_seq));memset(freeze_ms,0,sizeof(freeze_ms));
    memset(history,0,sizeof(history));memset(displacement,0,sizeof(displacement));memset(instantaneous,0,sizeof(instantaneous));
}
/* A stop cancels only queued work belonging to its own axis. It has a separate
 * mailbox so a full regular queue cannot reject a stop or stop the other axis. */
static void cancel_queued_axis(unsigned a,int cancel_parameters){
    uint8_t i;for(i=queue_read;i!=queue_write;i=(uint8_t)((i+1u)%COMMAND_QUEUE_SIZE)){
        if(queue[i].kind==0)queue[i].command[a].opcode=0;
        else if(queue[i].kind==0xe0u&&queue[i].axis==a+1u&&
                (queue[i].selector==TT_ROLL_HOLD_START||queue[i].selector==TT_ROLL_HOLD_UPDATE)){
            memset(&queue[i],0,sizeof(queue[i]));
        }
        else if(cancel_parameters&&queue[i].axis==a+1u&&
                (queue[i].kind==0xd1||queue[i].kind==0xc6||queue[i].kind==0xd3||
                 queue[i].kind==0xd6||queue[i].kind==0xc4||queue[i].kind==0xc8||
                 queue[i].kind==0xc9)){
            memset(&queue[i],0,sizeof(queue[i]));
        }
    }
}
/* Called by TIM1 or with its interrupt masked; never apply a zero without
 * space to acknowledge its request ID. */
static TT_ZeroReply *reserve_zero_reply(const TT_Event *event)
{
    const uint8_t next=(uint8_t)((zero_reply_write+1u)%COMMAND_QUEUE_SIZE);
    if(next==zero_reply_read)return NULL;
    TT_ZeroReply *const reply=&zero_replies[zero_reply_write];
    reply->axis=event->axis;
    reply->request_id=event->zero_request_id;
    reply->result=TT_ZERO_BUSY;
    zero_reply_write=next;
    return reply;
}

static void fill_limit_reply(TT_LimitReply *reply,uint8_t wire_axis,
                             uint16_t request_id,uint8_t result)
{
    memset(reply,0,sizeof(*reply));
    reply->axis=wire_axis;
    reply->request_id=request_id;
    reply->result=result;
    if(wire_axis==1u||wire_axis==3u){
        const AngleLimit *const limit=&angle_limit[wire_axis-1u];
        reply->flags=limit->flags;
        reply->alarm=limit->alarm;
        reply->limit_lower=limit->lower;
        reply->limit_upper=limit->upper;
    }
}

/* TIM1 or main with its interrupt masked. Do not mutate without a response slot. */
static TT_LimitReply *reserve_limit_reply(const TT_Event *event)
{
    const uint8_t next=(uint8_t)((limit_reply_write+1u)%COMMAND_QUEUE_SIZE);
    if(next==limit_reply_read)return NULL;
    TT_LimitReply *const reply=&limit_replies[limit_reply_write];
    fill_limit_reply(reply,event->axis,event->limit_request_id,TT_LIMIT_BUSY);
    limit_reply_write=next;
    return reply;
}

static int32_t signed_position_delta(uint32_t position,uint32_t previous)
{
    const uint32_t count=(position-previous)&FPGA_IO_ENC_CONTROL_POSITION_MASK;
    const uint32_t modulo=FPGA_IO_ENC_CONTROL_POSITION_MASK+1u;
    return count<modulo/2u?(int32_t)count:(int32_t)count-(int32_t)modulo;
}

static double limit_angle(const AngleLimit *limit)
{
    return (double)limit->angle_count*360.0/(FPGA_IO_ENC_CONTROL_POSITION_MASK+1u);
}

static double lower_angle(const AngleLimit *limit){return (double)limit->lower/ANGLE_LIMIT_SCALE;}
static double upper_angle(const AngleLimit *limit){return (double)limit->upper/ANGLE_LIMIT_SCALE;}

static uint8_t limit_side(const AngleLimit *limit,double angle)
{
    if((limit->flags&TT_LIMIT_LOWER)&&angle<=lower_angle(limit))return TT_LIMIT_LOWER_ALARM;
    if((limit->flags&TT_LIMIT_UPPER)&&angle>=upper_angle(limit))return TT_LIMIT_UPPER_ALARM;
    return TT_LIMIT_NO_ALARM;
}

static int outside_limits(const AngleLimit *limit,double angle)
{
    return ((limit->flags&TT_LIMIT_LOWER)&&angle<lower_angle(limit))||
           ((limit->flags&TT_LIMIT_UPPER)&&angle>upper_angle(limit));
}

static void limit_update_alarm(uint8_t axis,uint8_t side)
{
    AngleLimit *const limit=&angle_limit[axis];
    if(limit->alarm==side)return;
    limit->alarm=side;
    limit->recovery_armed=0u;
    limit_status_pending|=(uint8_t)(1u<<axis);
}

static void stop_axis_on_fault(uint8_t axis,uint8_t error)
{
    angle_limit[axis].recovery_armed=0u;
    cancel_queued_axis(axis,0);
    VelCtrl_StopFaultAxis(axis);
    axis_state[axis].speed_stable_ms=0u;
    reject_axis(axis,error);
    parameter_pending|=(uint8_t)(1u<<axis);
}

static void stop_axis_on_lock(uint8_t axis)
{
    /* 机械锁紧属于外部联锁而非编码器硬件故障：立即停机归零，不锁存 watchdog 报警，
     * 同时置位 roll_auto_suppressed[axis]，确保开锁后不会自动重新使能，必须按复位按钮（或人工操作）后才恢复。 */
    angle_limit[axis].recovery_armed=0u;
    cancel_queued_axis(axis,0);
    VelCtrl_SetTargetAxis(axis,0.0f);
    VelCtrl_EnableAxis(axis,0u);
    axis_state[axis].speed_stable_ms=0u;
    roll_auto_suppressed[axis]=1u;
    reject_axis(axis,LOCK_INTERLOCK_FAULT);
    parameter_pending|=(uint8_t)(1u<<axis);
    stab_pid_status_mask|=(uint8_t)(1u<<axis);
}

static int axis_enabled_or_pending(uint8_t axis)
{
    VelCtrl_Status_t status;
    VelCtrl_Config_t config;
    VelCtrl_GetStatusAxis(axis,&status);
    VelCtrl_GetConfigAxis(axis,&config);
    return status.enabled||config.enable_pending;
}

static void limit_handle_unusable_feedback(uint8_t axis,int lost_continuity)
{
    AngleLimit *const limit=&angle_limit[axis];
    const int enabled=axis_enabled_or_pending(axis);
    if(lost_continuity&&!limit->tracking_lost){
        limit->tracking_lost=1u;
        if(!enabled){
            cancel_queued_axis(axis,0);
            reject_axis(axis,ANGLE_LIMIT_FEEDBACK_ERROR);
            parameter_pending|=(uint8_t)(1u<<axis);
        }
    }
    if(enabled)stop_axis_on_fault(axis,ANGLE_LIMIT_FEEDBACK_ERROR);
}

static int limit_recovery_moved_outward(AngleLimit *limit,uint8_t side)
{
    const int64_t inward=side==TT_LIMIT_LOWER_ALARM?
        limit->angle_count-limit->recovery_best_count:
        limit->recovery_best_count-limit->angle_count;
    if(inward>0)limit->recovery_best_count=limit->angle_count;
    return inward< -ANGLE_LIMIT_RECOVERY_NOISE_COUNTS;
}

static void limit_seed(AngleLimit *limit,const FPGA_IO_Enc_t *sample)
{
    limit->angle_count=signed_position_delta(sample->position,0u);
    limit->last_count=sample->position;
    limit->last_seq=sample->sample_seq;
    limit->needs_seed=0u;
}

static void monitor_angle_limit(uint8_t axis)
{
    AngleLimit *const limit=&angle_limit[axis];
    if(!limit->flags)return;
    if(limit->tracking_lost||limit->coordinate_error){
        limit_handle_unusable_feedback(axis,0);
        return;
    }

    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    const int fresh=FPGA_IO_Ready()&&!FPGA_IO_Fault()&&VelCtrl_FeedbackFreshAxis(axis)&&
                    FPGA_IO_ENC_FeedbackValid(sample);
    if(limit->needs_seed){
        if(!fresh){
            limit_handle_unusable_feedback(axis,0);
            return;
        }
        limit_seed(limit,sample);
    }else{
        if(!fresh||sample->sample_seq==limit->last_seq){
            ++limit->stale_ticks;
            limit_handle_unusable_feedback(axis,limit->stale_ticks>ANGLE_LIMIT_MAX_SAMPLE_SPAN);
            return;
        }
        const uint16_t span=(uint16_t)(sample->sample_seq-limit->last_seq);
        if(span>ANGLE_LIMIT_MAX_SAMPLE_SPAN||limit->stale_ticks>=ANGLE_LIMIT_MAX_SAMPLE_SPAN){
            limit_handle_unusable_feedback(axis,1);
            return;
        }
        limit->stale_ticks=0u;
        limit->angle_count+=signed_position_delta(sample->position,limit->last_count);
        limit->last_count=sample->position;
        limit->last_seq=sample->sample_seq;
    }
    const uint8_t side=limit_side(limit,limit_angle(limit));
    const uint8_t prior_side=limit->alarm;
    limit_update_alarm(axis,side);
    if(side==TT_LIMIT_NO_ALARM)return;
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    /* 稳台模式下由稳台控制器接管超限（编码器回零保持+定时恢复），不直接撤使能停机。 */
    if(roll_hold_owns_axis(axis))return;
#endif

    if(!limit->recovery_armed||limit_recovery_moved_outward(limit,side)){
        if(axis_enabled_or_pending(axis))stop_axis_on_fault(axis,ANGLE_LIMIT_REJECTED);
        else if(side!=prior_side)cancel_queued_axis(axis,0);
    }
}

static int axis_at_rest(const VelCtrl_Status_t *status)
{
    return fabsf(status->vel_dps)<=STOP_SPEED_DPS&&fabsf(status->out_v)<=.0001f;
}

static uint8_t apply_limit_request(const TT_Event *event)
{
    if(event->axis!=1u&&event->axis!=3u)return TT_LIMIT_INVALID_AXIS;
    if(event->kind==0xd9&&event->selector==TT_LIMIT_QUERY)return TT_LIMIT_OK;
    if(storage_busy||capture.state==1u||capture.state==2u||capture.download_pending)
        return TT_LIMIT_BUSY;

    const uint8_t axis=event->axis-1u;
    AngleLimit *const limit=&angle_limit[axis];
    AngleLimit next=*limit;
    int setting=0;
    if(event->kind==0xc3){
        uint8_t flag;
        int32_t *bound;
        int32_t value;
        if(event->selector==TT_LIMIT_C3_LOWER){
            flag=TT_LIMIT_LOWER;bound=&next.lower;value=event->limit_lower;
        }else if(event->selector==TT_LIMIT_C3_UPPER){
            flag=TT_LIMIT_UPPER;bound=&next.upper;value=event->limit_upper;
        }else return TT_LIMIT_INVALID_RANGE;
        if(event->enabled){
            next.flags|=flag;*bound=value;setting=1;
        }else{
            next.flags&=(uint8_t)~flag;*bound=0;
        }
    }else if(event->selector==TT_LIMIT_SET){
        next.flags=TT_LIMIT_LOWER|TT_LIMIT_UPPER;
        next.lower=event->limit_lower;
        next.upper=event->limit_upper;
        setting=1;
    }else if(event->selector==TT_LIMIT_DISABLE){
        next.flags=0u;next.lower=next.upper=0;
    }else return TT_LIMIT_INVALID_RANGE;

    if(((next.flags&TT_LIMIT_LOWER)&&(next.lower<= -ANGLE_LIMIT_HALF_TURN||next.lower>0))||
       ((next.flags&TT_LIMIT_UPPER)&&(next.upper<0||next.upper>=ANGLE_LIMIT_HALF_TURN))||
       (next.flags==(TT_LIMIT_LOWER|TT_LIMIT_UPPER)&&next.lower>=next.upper))
        return TT_LIMIT_INVALID_RANGE;

    VelCtrl_Status_t status;
    VelCtrl_Config_t config;
    VelCtrl_GetStatusAxis(axis,&status);
    VelCtrl_GetConfigAxis(axis,&config);
    if(status.enabled||config.enable_pending||!axis_at_rest(&status))
        return TT_LIMIT_NOT_STOPPED;
    if(!FPGA_IO_Ready()||FPGA_IO_Fault()||!VelCtrl_FeedbackFreshAxis(axis))
        return TT_LIMIT_INVALID_FEEDBACK;
    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    if(!FPGA_IO_ENC_FeedbackValid(sample))return TT_LIMIT_INVALID_FEEDBACK;
    if((setting&&limit->coordinate_error)||
       (next.flags&&(limit->tracking_lost||limit->stale_ticks||limit->needs_seed)))return TT_LIMIT_INVALID_FEEDBACK;
    if(!limit->flags&&next.flags){
        limit_seed(&next,sample);
    }
    if(setting&&outside_limits(&next,limit_angle(&next)))return TT_LIMIT_INVALID_RANGE;

    if(next.flags){
        next.recovery_armed=0u;
        next.alarm=next.coordinate_error?TT_LIMIT_NO_ALARM:limit_side(&next,limit_angle(&next));
        *limit=next;
    }else{
        *limit=(AngleLimit){.coordinate_error=next.coordinate_error};
    }
    if(axis_state[axis].last_error==ANGLE_LIMIT_FEEDBACK_ERROR||
       axis_state[axis].last_error==ANGLE_LIMIT_REJECTED)
        axis_state[axis].last_error=0u;
    cancel_queued_axis(axis,0);
    limit_status_pending|=(uint8_t)(1u<<axis);
    ++axis_state[axis].revision;
    parameter_pending|=(uint8_t)(1u<<axis);
    return TT_LIMIT_OK;
}

static void fill_protection_reply(TT_ProtectionReply *reply,uint8_t wire_axis,
                                  uint16_t request_id,uint8_t result)
{
    memset(reply,0,sizeof(*reply));
    reply->axis=wire_axis;
    reply->request_id=request_id;
    reply->result=result;
    if(wire_axis==1u||wire_axis==3u){
        const Protection *const state=&protection[wire_axis-1u];
        reply->flags=state->flags;
        reply->alarm=state->alarm;
        reply->trip_value=state->trip_value;
        memcpy(reply->threshold,state->threshold,sizeof(reply->threshold));
    }
}

static TT_ProtectionReply *reserve_protection_reply(const TT_Event *event)
{
    const uint8_t next=(uint8_t)((protection_reply_write+1u)%COMMAND_QUEUE_SIZE);
    if(next==protection_reply_read)return NULL;
    TT_ProtectionReply *const reply=&protection_replies[protection_reply_write];
    const uint8_t result=(event->axis==1u||event->axis==3u)?
        TT_PROTECTION_BUSY:TT_PROTECTION_INVALID_AXIS;
    fill_protection_reply(reply,event->axis,event->protection_request_id,result);
    protection_reply_write=next;
    return reply;
}

static int protection_sample_usable(uint8_t axis,const FPGA_IO_Enc_t *sample)
{
    return FPGA_IO_Ready()&&!FPGA_IO_Fault()&&VelCtrl_FeedbackFreshAxis(axis)&&
        FPGA_IO_ENC_FeedbackValid(sample);
}

static void roll_update_standstill(uint8_t axis,uint32_t now)
{
    if(!ROLL_HOLD_SUPPORTED||!zero_uses_native_biss_count(axis))return;
    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    RollStandstill *const still=&roll_standstill[axis];
    if(!FPGA_IO_Ready()||FPGA_IO_Fault()||!FPGA_IO_ENC_FeedbackValid(sample)){
        still->observed=still->quiet_ms=0u;
        return;
    }
    const uint32_t elapsed=now-still->last_tick;
    const uint16_t sequence_step=(uint16_t)(sample->sample_seq-still->last_seq);
    /* FPGA and host ticks can occasionally repeat a publication. Retain the
     * previous bound for one tick, but advance only on a fresh position. */
    if(still->observed&&!sequence_step){
        if(elapsed>=ROLL_NATIVE_STANDSTILL_MAX_GAP)still->observed=still->quiet_ms=0u;
        return;
    }
    if(!VelCtrl_FeedbackFreshAxis(axis)){
        still->observed=still->quiet_ms=0u;
        return;
    }
    const uint32_t count=FPGA_IO_ENC_BasePosition(sample);
    const int32_t offset=signed_position_delta(count,still->origin);
    const int32_t lowest=offset<still->lowest?offset:still->lowest;
    const int32_t highest=offset>still->highest?offset:still->highest;
    /* Native 18-bit codes spaced 0.00137 degrees can alternate at rest.
     * Only accept one adjacent pair across a run of fresh, near-1 kHz samples. */
    if(!still->observed||!elapsed||elapsed>ROLL_NATIVE_STANDSTILL_MAX_GAP||
       sequence_step>ROLL_NATIVE_STANDSTILL_MAX_GAP||
       highest-lowest>(1<<FPGA_IO_BISS_TO_CONTROL_SHIFT)){
        still->origin=count;
        still->lowest=still->highest=0;
        still->quiet_ms=0u;
    }else{
        still->lowest=lowest;
        still->highest=highest;
        const uint32_t quiet_ms=still->quiet_ms+elapsed;
        still->quiet_ms=(uint8_t)(quiet_ms<ROLL_NATIVE_STANDSTILL_MS?quiet_ms:ROLL_NATIVE_STANDSTILL_MS);
    }
    still->observed=1u;
    still->last_tick=now;
    still->last_seq=sample->sample_seq;
}

static int roll_native_stopped(uint8_t axis,const VelCtrl_Status_t *speed,
                               const PosCtrl_Status_t *position,uint8_t velocity_mode)
{
    if(roll_standstill[axis].quiet_ms<ROLL_NATIVE_STANDSTILL_MS||!isfinite(speed->vel_dps)||
       !isfinite(speed->target_ramp))return 0;
    if(!velocity_mode&&position->active){
        const double native_count_deg=360.0/(1u<<FPGA_IO_BISS_POSITION_BITS);
        return !position->profile_busy&&fabs(position->err)<=native_count_deg&&
               fabsf(speed->target_ramp)<=STOP_SPEED_DPS;
    }
    return fabsf(speed->target_ramp)<=COMMAND_ZERO_DPS&&
           (!velocity_mode||fabsf(speed->target_set)<=COMMAND_ZERO_DPS);
}

static void protection_reset_acceleration(Protection *state)
{
    state->acceleration_head=state->acceleration_count=0u;
    state->recent_delta=state->prior_delta=0;
}

/* C7 changes the displayed coordinate, not the calibrated encoder base position. */
static void protection_seed_sample(Protection *state,const FPGA_IO_Enc_t *sample,uint32_t now)
{
    state->last_count=FPGA_IO_ENC_BasePosition(sample);
    state->last_seq=sample->sample_seq;
    state->last_tick=now;
    state->sample_count=1u;
    state->speed=0.0;
    protection_reset_acceleration(state);
}

static void protection_append_acceleration(Protection *state,int32_t delta)
{
    /* Older intervals leave the first 10 ms window as recent intervals enter
     * the next one. The count checks also discard any old ring data after reset. */
    const uint8_t head=state->acceleration_head;
    const uint8_t midpoint=(uint8_t)((head+PROTECTION_ACCEL_WINDOW_MS)%PROTECTION_ACCEL_HISTORY_MS);
    const int32_t middle=state->acceleration_count>=PROTECTION_ACCEL_WINDOW_MS?
        state->acceleration_deltas[midpoint]:0;
    const int32_t oldest=state->acceleration_count==PROTECTION_ACCEL_HISTORY_MS?
        state->acceleration_deltas[head]:0;
    state->recent_delta+=(int64_t)delta-middle;
    state->prior_delta+=(int64_t)middle-oldest;
    state->acceleration_deltas[head]=delta;
    state->acceleration_head=(uint8_t)((head+1u)%PROTECTION_ACCEL_HISTORY_MS);
    if(state->acceleration_count<PROTECTION_ACCEL_HISTORY_MS)++state->acceleration_count;
}

static double protection_acceleration(const Protection *state)
{
    const double interval=(double)PROTECTION_ACCEL_WINDOW_MS/1000.0;
    return (double)(state->recent_delta-state->prior_delta)*360.0/
        ((FPGA_IO_ENC_CONTROL_POSITION_MASK+1u)*interval*interval);
}

static int protection_update_samples(uint8_t axis,Protection *state,const FPGA_IO_Enc_t *sample)
{
    if(!protection_sample_usable(axis,sample)){
        state->sample_count=0u;
        protection_reset_acceleration(state);
        return 0;
    }

    const uint32_t now=App_Timer1_GetTick();
    if(state->sample_count==0u){
        protection_seed_sample(state,sample,now);
        return 1;
    }
    const uint16_t seq_span=(uint16_t)(sample->sample_seq-state->last_seq);
    if(seq_span==0u){
        state->sample_count=0u;
        protection_reset_acceleration(state);
        return 0;
    }
    const uint32_t elapsed=now-state->last_tick;
    const uint32_t span=seq_span>elapsed?seq_span:elapsed;
    if(span>PROTECTION_MAX_SAMPLE_SPAN){
        protection_seed_sample(state,sample,now);
        return 0;
    }

    const uint32_t count=FPGA_IO_ENC_BasePosition(sample);
    const int32_t delta=signed_position_delta(count,state->last_count);
    state->speed=(double)delta*360000.0/
        ((FPGA_IO_ENC_CONTROL_POSITION_MASK+1u)*(double)span);
    state->sample_count=2u;
    if(state->flags&TT_PROTECTION_ACCELERATION_ENABLED){
        if(span==1u)protection_append_acceleration(state,delta);
        else protection_reset_acceleration(state);
    }
    state->last_seq=sample->sample_seq;
    state->last_tick=now;
    state->last_count=count;
    return 1;
}

static int protection_exceeded(const Protection *state,uint8_t metric,double value)
{
    return (state->flags&(1u<<(metric-1u)))&&fabs(value)>(double)state->threshold[metric-1u]/100.0;
}

static int protection_measurements_ready(const Protection *state)
{
    return state->sample_count!=0u&&
        (!(state->flags&TT_PROTECTION_SPEED_ENABLED)||state->sample_count>=2u)&&
        (!(state->flags&TT_PROTECTION_ACCELERATION_ENABLED)||
         state->acceleration_count==PROTECTION_ACCEL_HISTORY_MS);
}

static uint32_t protection_trip_value(double value)
{
    const double centi=fabs(value)*100.0;
    return centi>=(double)UINT32_MAX-.5?UINT32_MAX:(uint32_t)(centi+.5);
}

static void protection_trip(uint8_t axis,uint8_t alarm,double value)
{
    Protection *const state=&protection[axis];
    if(state->alarm==TT_PROTECTION_NO_ALARM){
        state->alarm=alarm;
        state->trip_value=alarm==TT_PROTECTION_FEEDBACK_ALARM?0u:protection_trip_value(value);
        protection_status_pending|=(uint8_t)(1u<<axis);
    }
    stop_axis_on_fault(axis,PROTECTION_TRIPPED);
}

static void monitor_protection(uint8_t axis)
{
    Protection *const state=&protection[axis];
    if(!state->flags&&state->alarm==TT_PROTECTION_NO_ALARM)return;

    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    const int usable=protection_update_samples(axis,state,sample);
    if(!axis_enabled_or_pending(axis))return;
    if(!usable||!protection_measurements_ready(state)){
        protection_trip(axis,TT_PROTECTION_FEEDBACK_ALARM,0.0);
        return;
    }
    if((state->flags&TT_PROTECTION_POSITION_ERROR_ENABLED)&&!axis_state[axis].velocity_mode){
        PosCtrl_Status_t position;
        PosCtrl_GetStatusAxis(axis,&position);
        if(position.active){
            /* Match the planner's published float angle representation at rest. */
            const float angle=(float)((double)sample->position*360.0/
                (FPGA_IO_ENC_CONTROL_POSITION_MASK+1u));
            double error=(double)position.ref_pos-angle;
            if(!isfinite(error)){
                protection_trip(axis,TT_PROTECTION_FEEDBACK_ALARM,0.0);
                return;
            }
            if(error>=180.0)error-=360.0;
            if(error< -180.0)error+=360.0;
            if(protection_exceeded(state,TT_PROTECTION_POSITION_ERROR,error)){
                protection_trip(axis,TT_PROTECTION_POSITION_ERROR,error);
                return;
            }
        }
    }
    if(protection_exceeded(state,TT_PROTECTION_SPEED,state->speed)){
        protection_trip(axis,TT_PROTECTION_SPEED,state->speed);
        return;
    }
    if(state->flags&TT_PROTECTION_ACCELERATION_ENABLED){
        const double acceleration=protection_acceleration(state);
        if(protection_exceeded(state,TT_PROTECTION_ACCELERATION,acceleration))
            protection_trip(axis,TT_PROTECTION_ACCELERATION,acceleration);
    }
}

static uint8_t apply_protection_request(const TT_Event *event)
{
    if(event->axis!=1u&&event->axis!=3u)return TT_PROTECTION_INVALID_AXIS;
    if(event->kind==0xdb)return TT_PROTECTION_OK;
    if(event->selector<TT_PROTECTION_POSITION_ERROR||event->selector>TT_PROTECTION_ACCELERATION||
       (event->enabled&&event->protection_threshold>TT_PROTECTION_THRESHOLD_MAX))
        return TT_PROTECTION_INVALID_RANGE;
    if(storage_busy||capture.state==1u||capture.state==2u||capture.download_pending)
        return TT_PROTECTION_BUSY;

    const uint8_t axis=event->axis-1u;
    VelCtrl_Status_t status;
    VelCtrl_Config_t config;
    VelCtrl_GetStatusAxis(axis,&status);
    VelCtrl_GetConfigAxis(axis,&config);
    if(status.enabled||config.enable_pending||!axis_at_rest(&status))
        return TT_PROTECTION_NOT_STOPPED;
    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    if(!protection_sample_usable(axis,sample))return TT_PROTECTION_INVALID_FEEDBACK;

    Protection *const state=&protection[axis];
    const uint8_t index=event->selector-1u;
    const uint8_t flag=(uint8_t)(1u<<index);
    if(event->enabled){
        if(!state->flags&&state->alarm==TT_PROTECTION_NO_ALARM)
            protection_seed_sample(state,sample,App_Timer1_GetTick());
        if(flag==TT_PROTECTION_ACCELERATION_ENABLED&&!(state->flags&flag))
            protection_reset_acceleration(state);
        state->flags|=flag;
        state->threshold[index]=event->protection_threshold;
    }else{
        state->flags&=(uint8_t)~flag;
        state->threshold[index]=0u;
        if(flag==TT_PROTECTION_ACCELERATION_ENABLED)protection_reset_acceleration(state);
    }
    cancel_queued_axis(axis,0);
    ++axis_state[axis].revision;
    protection_status_pending|=(uint8_t)(1u<<axis);
    parameter_pending|=(uint8_t)(1u<<axis);
    return TT_PROTECTION_OK;
}

static uint8_t validate_protection_enable(uint8_t axis,const VelCtrl_Status_t *velocity)
{
    const Protection *const state=&protection[axis];
    if(!state->flags&&state->alarm==TT_PROTECTION_NO_ALARM)return 0u;
    if(!protection_measurements_ready(state))
        return state->alarm==TT_PROTECTION_NO_ALARM?4u:PROTECTION_TRIPPED;
    if((state->alarm!=TT_PROTECTION_NO_ALARM&&(!axis_at_rest(velocity)||state->sample_count<2u||
        fabs(state->speed)>STOP_SPEED_DPS))||
       protection_exceeded(state,TT_PROTECTION_SPEED,state->speed))
        return PROTECTION_TRIPPED;
    if((state->flags&TT_PROTECTION_ACCELERATION_ENABLED)&&
       protection_exceeded(state,TT_PROTECTION_ACCELERATION,protection_acceleration(state)))
        return PROTECTION_TRIPPED;
    return 0u;
}

static void fill_direction_reply(TT_DirectionReply *reply,
                                 const TT_Event *event,uint8_t result)
{
    memset(reply,0,sizeof(*reply));
    reply->axis=event->axis;
    reply->operation=event->kind==0xddu?0u:event->kind;
    reply->request_id=event->direction_request_id;
    reply->result=result;
    if(event->axis==1u||event->axis==3u){
        const uint8_t axis=event->axis-1u;
        reply->da=FPGA_IO_DirectionAxis(axis,0u);
        reply->measurement=FPGA_IO_DirectionAxis(axis,1u);
        reply->rearm_blocked=FPGA_IO_DirectionsMatchedAxis(axis)?0u:1u;
    }
}

static TT_DirectionReply *reserve_direction_reply(const TT_Event *event)
{
    const uint8_t next=(uint8_t)((direction_reply_write+1u)%COMMAND_QUEUE_SIZE);
    if(next==direction_reply_read)return NULL;
    TT_DirectionReply *const reply=&direction_replies[direction_reply_write];
    const uint8_t result=(event->axis==1u||event->axis==3u)?
        TT_DIRECTION_BUSY:TT_DIRECTION_INVALID_AXIS;
    fill_direction_reply(reply,event,result);
    direction_reply_write=next;
    return reply;
}

static void invalidate_overshoot(uint8_t axis)
{
    Overshoot *const move=&overshoot[axis];
    const uint32_t move_id=move->move_id;
    memset(move,0,sizeof(*move));
    move->move_id=move_id;
    overshoot_pending|=(uint8_t)(1u<<axis);
}

static void rebase_measurement_direction(uint8_t axis)
{
    invalidate_overshoot(axis);
    VelCtrl_RebaseFeedbackAxis(axis);
    PosCtrl_RebaseFeedbackAxis(axis);

    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    previous_pos[axis]=sample->position;
    previous_seq[axis]=sample->sample_seq;
    first[axis]=0u;
    freeze_ms[axis]=0u;
    memset(history[axis],0,sizeof(history[axis]));
    displacement[axis]=0;
    instantaneous[axis]=0.f;
    memset(&display_average[axis==0u?0u:1u],0,sizeof(display_average[0]));
    display_tail=display_head; /* Queued D7 frames include both axes. */

    Protection *const state=&protection[axis];
    if(state->flags||state->alarm!=TT_PROTECTION_NO_ALARM)
        protection_seed_sample(state,sample,App_Timer1_GetTick());
}

static uint8_t apply_direction_request(const TT_Event *event)
{
    if(event->axis!=1u&&event->axis!=3u)return TT_DIRECTION_INVALID_AXIS;
    if(event->kind==0xddu)return TT_DIRECTION_OK;
    if(event->selector!=1u&&event->selector!=2u)return TT_DIRECTION_INVALID_VALUE;
    if(storage_busy||capture.state==1u||capture.state==2u||capture.download_pending)
        return TT_DIRECTION_BUSY;

    const uint8_t axis=event->axis-1u;
    const uint8_t measurement=event->kind==0xc9u;
    VelCtrl_Status_t status;
    VelCtrl_Config_t config;
    VelCtrl_GetStatusAxis(axis,&status);
    VelCtrl_GetConfigAxis(axis,&config);
    if(status.enabled||config.enable_pending||!axis_at_rest(&status))
        return TT_DIRECTION_NOT_STOPPED;
    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    if(!protection_sample_usable(axis,sample))return TT_DIRECTION_INVALID_FEEDBACK;
    if(FPGA_IO_DirectionAxis(axis,measurement)==event->selector)return TT_DIRECTION_OK;
    if(measurement&&angle_limit[axis].flags)return TT_DIRECTION_LIMITS_ACTIVE;
    if(!FPGA_IO_SetDirectionAxis(axis,measurement,event->selector))
        return TT_DIRECTION_INVALID_FEEDBACK;

    if(measurement)rebase_measurement_direction(axis);
    else FPGA_IO_DAC_WriteIsr(axis,0x8000u);

    cancel_queued_axis(axis,0);
    if(axis_state[axis].last_error==DIRECTION_UNMATCHED)axis_state[axis].last_error=0u;
    ++axis_state[axis].revision;
    parameter_pending|=(uint8_t)(1u<<axis);
    return TT_DIRECTION_OK;
}

static uint8_t apply_mechanical_zero(uint8_t wire_axis)
{
    if(wire_axis!=1u&&wire_axis!=3u)return TT_ZERO_INVALID_AXIS;
    if(storage_busy||capture.state==1u||capture.state==2u||capture.download_pending)
        return TT_ZERO_BUSY;

    const uint8_t axis=wire_axis-1u;
    if(angle_limit[axis].flags)return TT_ZERO_LIMIT_ACTIVE;
    VelCtrl_Status_t status;
    VelCtrl_Config_t config;
    VelCtrl_GetStatusAxis(axis,&status);
    VelCtrl_GetConfigAxis(axis,&config);
    const RollHold *const hold=&roll_holds[axis];
    const int stabilizing=roll_hold_owns_axis(axis)&&
        hold->state==TT_ROLL_HOLD_ACTIVE&&!hold->arming
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
        &&!hold->cage_active
#endif
        ;
    if(!stabilizing&&(status.enabled||config.enable_pending))return TT_ZERO_NOT_STOPPED;
    if(!FPGA_IO_Ready()||FPGA_IO_Fault()||!VelCtrl_FeedbackFreshAxis(axis))
        return TT_ZERO_INVALID_FEEDBACK;
    if(!stabilizing&&!(fabsf(status.vel_dps)<=STOP_SPEED_DPS&&fabsf(status.out_v)<=.0001f))
        return TT_ZERO_NOT_STOPPED;
    if(stabilizing&&(status.watchdog||!status.enabled))return TT_ZERO_NOT_STOPPED;

    const uint32_t old_position=FPGA_IO_ENC_Position(axis);
    if(!FPGA_IO_ENC_SetMechanicalZeroNow(axis))return TT_ZERO_INVALID_FEEDBACK;
    angle_limit[axis].coordinate_error=0u;

    invalidate_overshoot(axis);
    /* 稳台运行中 VelCtrl/Protection 使用与机械零位无关的 BasePosition，
     * 不重置速度环状态即可实现无扰置零。 */
    if(!stabilizing){
        VelCtrl_RebaseFeedbackAxis(axis);
        PosCtrl_RebaseFeedbackAxis(axis);
    }
    /* The speed ring contains displacements. Shift only its position origin
     * so the first delta after rebasing measures physical motion as usual. */
    previous_pos[axis]=(previous_pos[axis]-old_position)&((1u<<bits[axis])-1u);
    memset(&display_average[axis==0u?0u:1u],0,sizeof(display_average[0]));
    display_tail=display_head; /* Shared D7 frames may still contain the old angle. */
    cancel_queued_axis(axis,0);
    axis_state[axis].speed_stable_ms=0u;
    axis_state[axis].last_error=0u;
    ++axis_state[axis].revision;
    parameter_pending|=(uint8_t)(1u<<axis);
    return TT_ZERO_OK;
}

void Binary_Task(void){
    uint8_t bytes[USART_MAX_SEND_LEN];uint16_t n,i;TT_Event e;
    n=Uart_rxData_get(UART_DEBUG_PORT,bytes,sizeof(bytes));
    for(i=0;i<n;++i)if(TT_Feed(&parser,bytes[i],&e)){
        /* Coalesce readback requests outside the motion queue. */
        if(e.kind==0xe2u){digital_status_pending=1u;continue;}
        uint32_t mask=__get_PRIMASK();uint8_t next;unsigned a;int work=e.kind!=0;
        __disable_irq();
        if(e.kind==0xe0u&&e.selector==TT_ROLL_HOLD_STOP&&roll_axis_allowed(e.axis-1u)){
            const unsigned axis=e.axis-1u;
            cancel_queued_axis(axis,0);
            roll_stop_mask|=(uint8_t)(1u<<axis);
            work=0;
        }
        if(e.kind==0)for(a=0;a<3;++a){
            if(safe_command(e.command[a].opcode)){
                if(controlled(a)){cancel_queued_axis(a,1);urgent_stop_mask|=(uint8_t)(1u<<a);}
                e.command[a].opcode=0;
            }else if(e.command[a].opcode)work=1;
        }
        if(work){next=(uint8_t)((queue_write+1u)%COMMAND_QUEUE_SIZE);
            if(next==queue_read){
                if(e.kind==0xc7)(void)reserve_zero_reply(&e);
                else if(e.kind==0xc3||e.kind==0xd9)(void)reserve_limit_reply(&e);
                else if(e.kind==0xc4||e.kind==0xdb)(void)reserve_protection_reply(&e);
                else if(e.kind==0xc8||e.kind==0xc9||e.kind==0xdd)(void)reserve_direction_reply(&e);
                else if(e.kind==0){for(a=0;a<3;++a)if(e.command[a].opcode)reject_axis(a,5u);}
                else if(e.axis==1||e.axis==3)reject_axis(e.axis-1u,5u);else reject_all(5u);
            }else{queue[queue_write]=e;__DMB();queue_write=next;}
        }
        __DMB();__set_PRIMASK(mask);
    }
}
static float position_target(uint8_t axis,const TT_AxisCommand *command)
{
    const float angle=(float)((double)FPGA_IO_ENC_Position(axis)*360.0/33554432.0);
    return norm360(command->opcode==0x63?angle+command->p1:command->p1);
}

static float shortest_angle_delta(float target,float from)
{
    float delta=target-from;
    if(delta>=180.f)delta-=360.f;
    if(delta< -180.f)delta+=360.f;
    return delta;
}

static void finish_overshoot(uint8_t axis,uint8_t state)
{
    Overshoot *const move=&overshoot[axis];
    if(move->state!=TT_OVERSHOOT_TRACKING)return;
    move->state=state;
    move->sampled=0u;
    overshoot_pending|=(uint8_t)(1u<<axis);
}

static void start_overshoot(uint8_t axis,float target,const PosCtrl_Status_t *position)
{
    Overshoot *const move=&overshoot[axis];
    const uint32_t move_id=move->move_id+1u;
    memset(move,0,sizeof(*move));
    move->move_id=move_id;
    move->target=target;
    move->state=TT_OVERSHOOT_TRACKING;
    overshoot_pending|=(uint8_t)(1u<<axis);

    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    if(!protection_sample_usable(axis,sample)){
        finish_overshoot(axis,TT_OVERSHOOT_FEEDBACK_GAP);
        return;
    }

    const double measured=(double)sample->position*360.0/(FPGA_IO_ENC_CONTROL_POSITION_MASK+1u);
    const float angle=(float)measured;
    /* Match the planner on entry or retarget while preserving the raw-count
     * starting position. Both representations select negative at a 180° tie. */
    const float reference=position->active&&!axis_state[axis].velocity_mode?
        position->ref_pos:angle;
    const float plan_delta=shortest_angle_delta(target,reference);
    const double branch=shortest_angle_delta(reference,angle)+(double)plan_delta;
    const double raw_offset=(double)target-measured;
    move->direction=(plan_delta>0.f)-(plan_delta<0.f);
    move->goal_offset=raw_offset-360.0*round((raw_offset-branch)/360.0);
    move->last_count=sample->position;
    move->last_seq=sample->sample_seq;
    move->last_tick=App_Timer1_GetTick();
}

static void measure_overshoot(uint8_t axis,uint32_t now)
{
    Overshoot *const move=&overshoot[axis];
    if(move->state!=TT_OVERSHOOT_TRACKING||now==move->last_tick)return;

    const FPGA_IO_Enc_t *const sample=FPGA_IO_ENC_Data(axis);
    if(!protection_sample_usable(axis,sample)||now-move->last_tick!=1u||
       (uint16_t)(sample->sample_seq-move->last_seq)!=1u){
        finish_overshoot(axis,TT_OVERSHOOT_FEEDBACK_GAP);
        return;
    }
    move->travel_count+=signed_position_delta(sample->position,move->last_count);
    move->last_count=sample->position;
    move->last_seq=sample->sample_seq;
    move->last_tick=now;
    move->sampled=1u;

    const double travel=(double)move->travel_count*360.0/(FPGA_IO_ENC_CONTROL_POSITION_MASK+1u);
    const double excess=move->direction*(travel-move->goal_offset);
    if(excess>move->peak)move->peak=excess;
}

static void update_overshoot_settling(uint8_t axis,const VelCtrl_Status_t *velocity,
                                     const PosCtrl_Status_t *position)
{
    Overshoot *const move=&overshoot[axis];
    if(move->state!=TT_OVERSHOOT_TRACKING)return;
    if(!velocity->enabled||velocity->watchdog||position->direct_fault||axis_state[axis].velocity_mode){
        finish_overshoot(axis,TT_OVERSHOOT_INTERRUPTED);
        return;
    }
    if(!move->sampled)return;
    move->sampled=0u;
    if(position->active&&position->in_position&&!position->profile_busy){
        if(++move->settled_ms>=OVERSHOOT_SETTLE_MS)
            finish_overshoot(axis,TT_OVERSHOOT_COMPLETE);
    }else move->settled_ms=0u;
}

static void send_overshoot_report(uint32_t now)
{
    uint8_t due=overshoot_pending;
    for(uint8_t axis=0u;axis<=2u;axis+=2u){
        const uint32_t interval=overshoot[axis].state==TT_OVERSHOOT_TRACKING?
            OVERSHOOT_LIVE_REPORT_MS:OVERSHOOT_IDLE_REPORT_MS;
        if(now-overshoot_report_tick[axis]>=interval)due|=(uint8_t)(1u<<axis);
    }
    if(!due)return;

    const uint8_t axis=due&(1u<<overshoot_next_axis)?overshoot_next_axis:2u-overshoot_next_axis;
    const Overshoot *const move=&overshoot[axis];
    const double peak=round(move->peak*10000000.0);
    const TT_OvershootReport report={
        .axis=axis+1u,.state=move->state,.move_id=move->move_id,
        .target_1e5=(uint32_t)round((double)move->target*100000.0)%36000000u,
        .peak_1e7=peak>=UINT32_MAX?UINT32_MAX:(uint32_t)peak
    };
    TT_EncodeOvershootReport(overshoot_frame,&report);
    if(Uart_try_send(UART_DEBUG_PORT,overshoot_frame,TT_OVERSHOOT_REPORT_SIZE)){
        overshoot_pending&=(uint8_t)~(1u<<axis);
        overshoot_report_tick[axis]=now;
        overshoot_next_axis=2u-axis;
    }
}

static int limit_allows_position(const AngleLimit *limit,double from,double to)
{
    if(outside_limits(limit,to))return 0;
    const uint8_t side=limit_side(limit,from);
    if(side==TT_LIMIT_NO_ALARM)return 1;
    if(side==TT_LIMIT_LOWER_ALARM)return limit->recovery_armed&&to>from;
    return limit->recovery_armed&&to<from;
}

static uint8_t validate_angle_limit(uint8_t axis,const TT_AxisCommand *command,
                                    const PosCtrl_Status_t *position)
{
    const AngleLimit *const limit=&angle_limit[axis];
    if(!limit->flags)return 0u;
    if(command->opcode==0x69){
        if((limit->alarm==TT_LIMIT_LOWER_ALARM&&command->p1<0.f)||
           (limit->alarm==TT_LIMIT_UPPER_ALARM&&command->p1>0.f))
            return ANGLE_LIMIT_REJECTED;
        return 0u;
    }

    const float measured=(float)((double)FPGA_IO_ENC_Position(axis)*360.0/33554432.0);
    const float target=position_target(axis,command);
    const double current=limit_angle(limit);
    if(!limit_allows_position(limit,current,current+shortest_angle_delta(target,measured)))
        return ANGLE_LIMIT_REJECTED;
    /* An active position loop replans from its prior reference. Check that arc too. */
    if(position->active){
        const double previous_ref=current+shortest_angle_delta(position->ref_pos,measured);
        if(!limit_allows_position(limit,previous_ref,previous_ref+
                                  shortest_angle_delta(target,position->ref_pos)))
            return ANGLE_LIMIT_REJECTED;
    }
    return 0u;
}

static uint8_t validate_command(unsigned a,const TT_AxisCommand *c,const VelCtrl_Status_t *vc,const PosCtrl_Status_t *pc){
    const uint8_t op=c->opcode;const float p1=c->p1,p2=c->p2;
    if(op==0||safe_command(op))return 0;
    if(roll_hold_owns_axis(a)||(!TT_ROLL_HOLD_SELECTABLE&&TT_ROLL_HOLD_AXIS==0u&&a==2u&&roll_hold_owns_axis(0u)))
        return ROLL_HOLD_OWNS_AXIS;
    if(op!=0x64&&!moving_command(op))return 3u;
    if(!FPGA_IO_Ready()||FPGA_IO_Fault())return 8u;
    if(angle_limit[a].tracking_lost||angle_limit[a].stale_ticks||angle_limit[a].needs_seed||
       angle_limit[a].coordinate_error)
        return ANGLE_LIMIT_FEEDBACK_ERROR;
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    /* Running control may hold the last output. New commands require a usable sample. */
    if(FPGA_IO_ENC_SyncClosedLoop((uint8_t)a)&&
       (!VelCtrl_FeedbackFreshAxis((uint8_t)a)||(op!=0x64&&vc->watchdog)))return 4u;
#endif
    if(op==0x64){
        const FPGA_IO_Enc_t *enc=FPGA_IO_ENC_Data((uint8_t)a);
        if(a==0u&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED)return 10u;
        if(!FPGA_IO_DirectionsMatchedAxis((uint8_t)a))return DIRECTION_UNMATCHED;
        if(!vc->enabled&&angle_limit[a].alarm!=TT_LIMIT_NO_ALARM&&!axis_at_rest(vc))
            return ANGLE_LIMIT_REJECTED;
        if(enc->online==0||freeze_ms[a]>=100)return 4u;
        return vc->enabled?0u:validate_protection_enable((uint8_t)a,vc);
    }
    if(!vc->enabled)return 4u;
    if(pc->active&&pc->profile_busy)return 7u;
    /* Feedback may remain parking=9 after enable; compare the actual control mode.
     * A physically quiet, finished position profile may select ZERO velocity even
     * with a residual position error. Nonzero speed still requires settled position.
     * This changes no enable line and does not bypass the busy-profile rejection. */
    if(axis_state[a].velocity_mode!=(op==0x69?1u:0u)&&!axis_stopped(vc,pc,axis_state[a].velocity_mode)){
        /* A cascaded axis keeps a small correction command while holding. Permit an
         * explicit zero-rate handover only when both actual and commanded speed
         * are within the existing stopped-speed bound. */
        const int cascade_holds = a==0u ? !POS_CTRL_CH0_MICRO_ENABLE : POS_CTRL_CH2_SCURVE_CASCADE_ENABLE;
        const float quiet_command_limit=cascade_holds?STOP_SPEED_DPS:COMMAND_ZERO_DPS;
        const int quiet_zero=op==0x69&&p1==0.f&&!pc->profile_busy&&
            fabsf(vc->vel_dps)<=STOP_SPEED_DPS&&fabsf(vc->target_ramp)<=quiet_command_limit;
        if(!quiet_zero)return 9u;
    }
    if(op==0x61||op==0x63){
        if(p1< -360.f||p1>360.f||p2<.001f||p2>2000.f||
           (PosCtrl_DirectAxis((uint8_t)a)&&(p2>POS_DIRECT_PLAN_VMAX_DPS||fabsf(vc->out_v)>POS_DIRECT_OUT_LIMIT_V)))
            return 2u;
    }else if(p1< -2000.f||p1>2000.f||p2<.001f||p2>100000.f)return 2u;
    return validate_angle_limit((uint8_t)a,c,pc);
}
static void roll_hold_exit(unsigned axis,uint8_t reason)
{
    RollHold *const hold=&roll_holds[axis];
    hold->state=reason==TT_ROLL_HOLD_NONE?TT_ROLL_HOLD_OFF:TT_ROLL_HOLD_FAULT;
    hold->reason=reason;
    hold->command=0.0f;
    axis_state[axis].motion_mode=9u;
    gyro_filter_reset_state((uint8_t)axis);
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK && TT_ROLL_HOLD_ATTITUDE_INTEGRAL
    hold->attitude_integral=0.0f;
    hold->attitude_quiet_ms=0u;
#endif
    hold->direction=0u;
    hold->arming=0u;
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    hold->cage_active=0u;
    hold->cage_limit_side=0u;
    hold->cage_quiet_ms=0u;
#endif
    axis_state[axis].motion_mode=9u;
    roll_status_mask|=(uint8_t)(1u<<axis);
}

static double encoder_signed_angle_deg(uint8_t axis)
{
    const uint32_t modulo=1u<<bits[axis];
    const uint32_t pos=FPGA_IO_ENC_Position(axis)&(modulo-1u);
    const int32_t signed_counts=pos>=(modulo>>1)?(int32_t)pos-(int32_t)modulo:(int32_t)pos;
    return (double)signed_counts*360.0/(double)modulo;
}

static int roll_input_usable(uint32_t now,uint32_t max_age,uint8_t attitude)
{
    return roll_input.seen&&now-roll_input.tick<max_age&&isfinite(roll_input.angle[attitude])&&
           (roll_input.status==INS_NAV_FINE_ALIGNMENT||roll_input.status==INS_NAV_AUTONOMOUS||
            roll_input.status==INS_NAV_INTEGRATED);
}

static int roll_limit_inhibit(unsigned axis)
{
    const AngleLimit *const limit=&angle_limit[axis];
    return
#if !ROLL_HOLD_LIMIT_CAGE_SUPPORTED
           limit->alarm||
#endif
           limit->tracking_lost||limit->stale_ticks||
           limit->needs_seed||limit->coordinate_error||protection[axis].alarm||
           (!TT_ROLL_HOLD_SELECTABLE&&axis==0u&&axis_enabled_or_pending(2u));
}

#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
static void roll_hold_cage_bounds(unsigned axis,double *lower_deg,double *upper_deg)
{
    const double def_deg=(double)roll_hold_cage_limit_deg(axis);
    double lo=-def_deg,hi=def_deg;
    if(axis<3u){
        const AngleLimit *const limit=&angle_limit[axis];
        if(limit->flags&TT_LIMIT_LOWER)lo=(double)limit->lower*1e-5;
        if(limit->flags&TT_LIMIT_UPPER)hi=(double)limit->upper*1e-5;
    }
    *lower_deg=lo;
    *upper_deg=hi;
}
#endif

static float roll_axis_sign(uint8_t direction)
{
    return direction==1u?-1.0f:1.0f;
}

#if !ROLL_HOLD_LIMIT_CAGE_SUPPORTED
static int roll_return_path_allowed(unsigned axis,float axis_delta)
{
    const AngleLimit *const limit=&angle_limit[axis];
    if(!limit->flags)return 1;
    const double current=limit_angle(limit);
    const double target=current+(double)axis_delta;
    return limit_allows_position(limit,current,target)&&limit_side(limit,target)==TT_LIMIT_NO_ALARM;
}
#endif

static int roll_wide_return(unsigned axis,uint8_t attitude)
{
    return axis==0u&&attitude==TT_ROLL_HOLD_ROLL;
}

static int roll_plan_return(unsigned axis,const RollHold *hold,uint8_t direction,int32_t *turns)
{
    *turns=0;
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    (void)axis;(void)hold;(void)direction;
    return 1;
#else
    if(!roll_wide_return(axis,hold->attitude))return 1;

    const float angle=roll_input.angle[hold->attitude];
    const float sign=roll_axis_sign(direction);
    float correction=sign*angle;
    if(!roll_return_path_allowed(axis,correction)){
        if(angle==0.0f)return 0;
        const int32_t alternate=angle>0.0f?-1:1;
        correction=sign*(angle+ROLL_FULL_TURN_DEG*(float)alternate);
        if(!roll_return_path_allowed(axis,correction))return 0;
        *turns=alternate;
    }
    return 1;
#endif
}

static float roll_update_attitude(RollHold *hold,float angle)
{
    const float delta=angle-hold->previous_angle;
    /* Preserve the selected route through the INS +/-180 degree wrap. */
    if(delta>ROLL_INS_ANGLE_MAX_DEG)--hold->attitude_turns;
    else if(delta< -ROLL_INS_ANGLE_MAX_DEG)++hold->attitude_turns;
    hold->previous_angle=angle;
    return angle+ROLL_FULL_TURN_DEG*(float)hold->attitude_turns;
}

#if TT_ROLL_HOLD_GYRO_DAMPING
static float roll_gyro_damping(RollHold *hold, uint32_t now)
{
    const float roll=fabsf(roll_input.angle[TT_ROLL_HOLD_ROLL]);
    const float pitch=fabsf(roll_input.angle[TT_ROLL_HOLD_PITCH]);
    const float tilt=fmaxf(roll,pitch);
    /* Near level, body gyro X and Y track the corresponding INS angle rates. */
    const float rate=roll_input.gyro_dps[hold->attitude==TT_ROLL_HOLD_ROLL?0u:1u];
    if(!roll_input.have_frame||now-roll_input.tick>=ROLL_GYRO_MAX_AGE_MS||
       !isfinite(roll)||!isfinite(pitch)||!isfinite(rate)||tilt>=ROLL_GYRO_OFF_ANGLE_DEG){
        hold->gyro_filtered=0.0f;
        hold->gyro_valid=0u;
        return 0.0f;
    }
    if(!hold->gyro_valid||roll_input.sequence!=hold->gyro_seq){
        const float filtered_in=gyro_filter_apply((uint8_t)(hold-roll_holds),rate);
        hold->gyro_filtered+=ROLL_GYRO_FILTER_ALPHA*(filtered_in-hold->gyro_filtered);
        hold->gyro_seq=roll_input.sequence;
        hold->gyro_valid=1u;
    }
    const float blend=fminf(1.0f,(ROLL_GYRO_OFF_ANGLE_DEG-tilt)/
                          (ROLL_GYRO_OFF_ANGLE_DEG-ROLL_GYRO_FULL_ANGLE_DEG));
    const float rate_outside_deadband=fmaxf(0.0f,fabsf(hold->gyro_filtered)-ROLL_GYRO_DEADBAND_DPS);
    const float damping=copysignf(fminf(ROLL_GYRO_LIMIT_DPS,ROLL_GYRO_GAIN*rate_outside_deadband),hold->gyro_filtered);
    return roll_axis_sign(hold->direction)*blend*damping;
}
#endif

static int roll_axis_ready_to_engage(uint8_t axis,const VelCtrl_Status_t *speed,
                                     const PosCtrl_Status_t *position,uint8_t velocity_mode,
                                     uint16_t engage_speed_tenths)
{
    const int native_feedback=zero_uses_native_biss_count(axis);
    if(engage_speed_tenths==0u){
        return native_feedback?roll_native_stopped(axis,speed,position,velocity_mode):
            axis_stopped(speed,position,velocity_mode);
    }
    if(!isfinite(speed->vel_dps)||!isfinite(speed->target_ramp))return 0;
    const float max_speed=0.1f*(float)engage_speed_tenths;
    if(fabsf(speed->vel_dps)>max_speed||fabsf(speed->target_ramp)>max_speed)return 0;
    if(!velocity_mode&&position->active)
        return !position->profile_busy&&(native_feedback?
            fabsf(position->err)<=POS_CTRL_ARRIVAL_TOL_DEG:position->in_position);
    return !velocity_mode||fabsf(speed->target_set)<=COMMAND_ZERO_DPS;
}

static float roll_handover_command(const RollHold *hold,const VelCtrl_Status_t *speed,
                                   uint32_t now,float rate_limit)
{
    float measured=isfinite(speed->vel_dps)?speed->vel_dps:0.0f;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    const float cross_tilt=fabsf(roll_input.angle[hold->attitude==TT_ROLL_HOLD_ROLL?
                                                  TT_ROLL_HOLD_PITCH:TT_ROLL_HOLD_ROLL]);
    const float weight=isfinite(cross_tilt)?
        fmaxf(0.0f,fminf(1.0f,(ROLL_RATE_FEEDBACK_OFF_DEG-cross_tilt)/
                              (ROLL_RATE_FEEDBACK_OFF_DEG-ROLL_RATE_FEEDBACK_FULL_DEG))):0.0f;
    if(weight>0.0f&&now-roll_input.tick<ROLL_RATE_FEEDBACK_FRESH_MS&&
       (roll_input.attitude_rate_mask&(1u<<hold->attitude))){
        const float inertial=-roll_axis_sign(hold->direction)*
                             roll_input.attitude_rate_dps[hold->attitude];
        if(isfinite(inertial))measured+=weight*(inertial-measured);
    }
#else
    (void)hold;
    (void)now;
#endif
    if(fabsf(measured)<=STOP_SPEED_DPS)return 0.0f;
    return fmaxf(-rate_limit,fminf(rate_limit,measured));
}

static void roll_hold_request(const TT_Event *event)
{
    const int tuning_protocol=event->roll_hold_protocol>=5u;
    const int preview_protocol=event->roll_hold_protocol>=6u;
    const int engage_protocol=event->roll_hold_protocol>=7u;
    if(event->selector==TT_ROLL_HOLD_QUERY){
        roll_report_protocol=event->roll_hold_protocol;
        if(!ROLL_HOLD_SUPPORTED)roll_report_protocol=1u;
        else if(tuning_protocol&&!ROLL_HOLD_TUNING_SUPPORTED)roll_report_protocol=4u;
        else if(preview_protocol&&!ROLL_HOLD_PREVIEW_SUPPORTED)roll_report_protocol=5u;
        else if(engage_protocol&&!ROLL_HOLD_ENGAGE_SUPPORTED)roll_report_protocol=6u;
        roll_status_mask|=roll_axis_mask();
        stab_pid_status_mask|=roll_axis_mask();
        if(!ROLL_HOLD_SUPPORTED)roll_holds[TT_ROLL_HOLD_AXIS].reason=TT_ROLL_HOLD_UNSUPPORTED;
        return;
    }
    const unsigned axis=event->axis-1u;
    if(!roll_axis_allowed(axis)||(tuning_protocol&&!ROLL_HOLD_TUNING_SUPPORTED)||
       (preview_protocol&&!ROLL_HOLD_PREVIEW_SUPPORTED)||
       (engage_protocol&&!ROLL_HOLD_ENGAGE_SUPPORTED)||
       (event->selector!=TT_ROLL_HOLD_START&&event->selector!=TT_ROLL_HOLD_UPDATE)){
        roll_status_mask|=roll_axis_mask();
        return;
    }
    const unsigned other=axis==0u?2u:0u;
    RollHold *const hold=&roll_holds[axis];
    if(ROLL_HOLD_SUPPORTED&&event->roll_hold_protocol>roll_report_protocol)
        roll_report_protocol=event->roll_hold_protocol;
    roll_status_mask|=(uint8_t)(1u<<axis);
#if ROLL_HOLD_TUNING_SUPPORTED
    TT_RollHoldTuning tuning;
    if(tuning_protocol){
        if((event->selector==TT_ROLL_HOLD_START&&roll_hold_owns_axis(axis))||
           !roll_hold_prepare_tuning((uint8_t)axis,event,&tuning)){
            hold->tuning_rejected=1u;
            return;
        }
        hold->tuning_rejected=0u;
        if(event->selector==TT_ROLL_HOLD_UPDATE){
            /* Commit the whole set in the control ISR, without reseeding the command or inner loop. */
            hold->tuning=tuning;
            hold->rate_limit_tenths=event->roll_hold_rate_tenths;
            hold->kp_tenths=event->roll_hold_kp_tenths;
            ++axis_state[axis].revision;
            parameter_pending|=(uint8_t)(1u<<axis);
            return;
        }
    }
#endif
    if(roll_hold_owns_axis(axis))return;
    if(roll_axis_locked((uint8_t)axis)){
        hold->reason=TT_ROLL_HOLD_LOCKED;
        return;
    }
    if(!ROLL_HOLD_SUPPORTED||(!TT_ROLL_HOLD_SELECTABLE&&event->attitude!=TT_ROLL_HOLD_ROLL)){
        hold->reason=TT_ROLL_HOLD_UNSUPPORTED;
        return;
    }
    hold->attitude=event->attitude;
    if(roll_hold_owns_axis(other)&&roll_holds[other].attitude==hold->attitude){
        hold->reason=TT_ROLL_HOLD_ATTITUDE_IN_USE;
        return;
    }
    if(roll_ready_ms[hold->attitude]<ROLL_READY_MS){
        hold->reason=TT_ROLL_HOLD_INS_NOT_READY;
        return;
    }
    const float angle=roll_input.angle[hold->attitude];
    if(fabsf(angle)>ROLL_INS_ANGLE_MAX_DEG){
        hold->reason=TT_ROLL_HOLD_EXCESSIVE_ANGLE;
        return;
    }
    if(roll_limit_inhibit(axis)){
        hold->reason=TT_ROLL_HOLD_LIMITS_OR_PROTECTION;
        return;
    }
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    /* 投入时编码器已在角度限位工作区外（多为未修机械零位），拒绝投入，
     * 不允许一投入就切编码器回零而大角度甩动框架。 */
    {
        double lo_deg,hi_deg;
        roll_hold_cage_bounds(axis,&lo_deg,&hi_deg);
        const double enc_deg=encoder_signed_angle_deg((uint8_t)axis);
        if(enc_deg<=lo_deg||enc_deg>=hi_deg){
            hold->reason=TT_ROLL_HOLD_ENCODER_OUT_OF_RANGE;
            return;
        }
    }
#endif
    VelCtrl_Status_t speed;
    PosCtrl_Status_t position;
    VelCtrl_GetStatusAxis((uint8_t)axis,&speed);
    PosCtrl_GetStatusAxis((uint8_t)axis,&position);
    const uint8_t velocity_mode=axis_state[axis].velocity_mode;
    const int native_feedback=zero_uses_native_biss_count((uint8_t)axis);
    uint16_t engage_tenths=roll_hold_engage_speed_tenths((uint8_t)axis);
#if ROLL_HOLD_ENGAGE_SUPPORTED
    if(engage_protocol){
        engage_tenths=tuning.engage_speed_tenths==PID_STORE_ENGAGE_SPEED_DEFAULT?
            TT_ROLL_HOLD_ENGAGE_SPEED_DEFAULT_TENTHS:tuning.engage_speed_tenths;
    }
#endif
    const int ready_to_engage=roll_axis_ready_to_engage((uint8_t)axis,&speed,&position,velocity_mode,engage_tenths);
    if(storage_busy||(speed.enabled&&speed.watchdog)||!isfinite(speed.vel_dps)||
       !protection_sample_usable((uint8_t)axis,FPGA_IO_ENC_Data((uint8_t)axis))||
       !FPGA_IO_DirectionsMatchedAxis((uint8_t)axis)||!ready_to_engage){
        hold->reason=TT_ROLL_HOLD_CH2_NOT_READY;
        return;
    }
    int32_t turns;
    if(!roll_plan_return(axis,hold,event->enabled,&turns)){
        hold->reason=TT_ROLL_HOLD_LIMITS_OR_PROTECTION;
        return;
    }
    if(!speed.enabled){
        const TT_AxisCommand enable={0x64u,0.0f,0.0f};
        const uint8_t error=validate_command(axis,&enable,&speed,&position);
        const int output_idle=(native_feedback||engage_tenths>0u)?fabsf(speed.out_v)<=.0001f:axis_at_rest(&speed);
        if(error||!output_idle||axis_enabled_or_pending((uint8_t)axis)||VelCtrl_EnableAxis((uint8_t)axis,1u)!=0){
            hold->reason=error==PROTECTION_TRIPPED?TT_ROLL_HOLD_LIMITS_OR_PROTECTION:TT_ROLL_HOLD_CH2_NOT_READY;
            return;
        }
    }
    finish_overshoot((uint8_t)axis,TT_OVERSHOOT_INTERRUPTED);
    if(speed.enabled&&PosCtrl_DirectAxis((uint8_t)axis)&&!velocity_mode)
        VelCtrl_SeedIntegratorAxis((uint8_t)axis,speed.out_v);
    hold->previous_angle=angle;
#if TT_ROLL_HOLD_GYRO_DAMPING
    hold->gyro_filtered=0.0f;
    hold->gyro_valid=0u;
#endif
    hold->attitude_turns=turns;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    hold->rate_valid=0u;
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
    hold->attitude_integral=0.0f;
    hold->attitude_quiet_ms=0u;
#endif
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
    hold->rate_mismatch=0u;
#endif
#endif
    hold->direction=event->enabled;
    if(event->enabled==1u||event->enabled==2u)hold->saved_direction=event->enabled;
    hold->rate_limit_tenths=event->roll_hold_rate_tenths?event->roll_hold_rate_tenths:TT_ROLL_HOLD_RATE_DEFAULT_TENTHS;
    hold->kp_tenths=event->roll_hold_kp_tenths?event->roll_hold_kp_tenths:TT_ROLL_HOLD_KP_DEFAULT_TENTHS;
#if TT_ROLL_HOLD_SINGLE_RAMP
    if(speed.enabled){
        const float rate_limit=0.1f*(float)hold->rate_limit_tenths;
        hold->command=fabsf(speed.target_ramp)>STOP_SPEED_DPS?speed.target_ramp:
            roll_handover_command(hold,&speed,App_Timer1_GetTick(),rate_limit);
    }else{
        hold->command=0.0f;
    }
#else
    hold->command=0.0f;
#endif
#if ROLL_HOLD_TUNING_SUPPORTED
    if(tuning_protocol)hold->tuning=tuning;
#endif
    hold->arming=(uint8_t)!speed.enabled;
    hold->state=speed.enabled?TT_ROLL_HOLD_ACTIVE:TT_ROLL_HOLD_OFF;
    hold->reason=TT_ROLL_HOLD_NONE;
    roll_auto_suppressed[axis]=0u;
    stab_pid_status_mask|=(uint8_t)(1u<<axis);
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    hold->cage_active=0u;
    hold->cage_limit_side=0u;
    hold->cage_quiet_ms=0u;
#endif
    axis_state[axis].motion_mode=TT_ROLL_HOLD_MODE;
    axis_state[axis].velocity_mode=1u;
    axis_state[axis].last_error=0u;
    ++axis_state[axis].revision;
    parameter_pending|=(uint8_t)(1u<<axis);
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    /* The next control tick will select the first usable gyro sample. */
    VelCtrl_SetStabilizationTargetAxis((uint8_t)axis,hold->command,0.0f,0.0f,1u);
#elif TT_ROLL_HOLD_SINGLE_RAMP
    VelCtrl_SetShapedTargetAxis((uint8_t)axis,hold->command);
#else
    VelCtrl_SetTargetAxis((uint8_t)axis,0.0f);
#endif
}

static void roll_hold_control(uint8_t axis,uint32_t now)
{
    if(!roll_hold_owns_axis(axis))return;
    RollHold *const hold=&roll_holds[axis];
    VelCtrl_Status_t speed;
    VelCtrl_GetStatusAxis(axis,&speed);
    const int awaiting_enable=hold->arming&&!speed.enabled&&axis_enabled_or_pending(axis);
    uint8_t reason=TT_ROLL_HOLD_NONE;
    float correction=0.0f;
    if(roll_axis_locked(axis)){
        reason=TT_ROLL_HOLD_LOCKED;
    }else if(roll_limit_inhibit(axis)){
        reason=TT_ROLL_HOLD_LIMITS_OR_PROTECTION;
    }else if(
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
             !hold->cage_active&&
#endif
             !roll_input_usable(now,hold->arming?ROLL_READY_SAMPLE_AGE_MS:ROLL_TIMEOUT_MS,hold->attitude)){
        reason=TT_ROLL_HOLD_INS_LOST;
    }else if((!speed.enabled&&!awaiting_enable)||speed.watchdog||
             !protection_sample_usable(axis,FPGA_IO_ENC_Data(axis))||!FPGA_IO_DirectionsMatchedAxis(axis)){
        reason=TT_ROLL_HOLD_CH2_LOST;
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    }else if(!hold->cage_active){
#else
    }else{
#endif
        const float angle=roll_input.angle[hold->attitude];
        if(fabsf(angle)>ROLL_INS_ANGLE_MAX_DEG){
            reason=TT_ROLL_HOLD_EXCESSIVE_ANGLE;
        }else{
            const int wide=roll_wide_return(axis,hold->attitude);
            const float error=wide?roll_update_attitude(hold,angle):angle;
            correction=roll_axis_sign(hold->direction)*error;
#if !ROLL_HOLD_LIMIT_CAGE_SUPPORTED
            if(wide&&!roll_return_path_allowed(axis,correction))
                reason=TT_ROLL_HOLD_LIMITS_OR_PROTECTION;
#endif
        }
    }
    if(reason!=TT_ROLL_HOLD_NONE){
        if(speed.enabled||awaiting_enable){
            if(reason==TT_ROLL_HOLD_LOCKED)stop_axis_on_lock(axis);
            else stop_axis_on_fault(axis,ROLL_HOLD_STOPPED_ON_FAULT);
        }else cancel_queued_axis(axis,0);
        if(reason!=TT_ROLL_HOLD_INS_LOST)
            roll_auto_suppressed[axis]=1u;
        roll_hold_exit(axis,reason);
        stab_pid_status_mask|=(uint8_t)(1u<<axis);
        return;
    }
    if(awaiting_enable)return;
    const float rate_limit=0.1f*(float)hold->rate_limit_tenths;
    if(hold->arming){
        hold->arming=0u;
        hold->state=TT_ROLL_HOLD_ACTIVE;
        axis_state[axis].motion_mode=TT_ROLL_HOLD_MODE;
        roll_status_mask|=(uint8_t)(1u<<axis);
#if TT_ROLL_HOLD_SINGLE_RAMP
        hold->command=roll_handover_command(hold,&speed,now,rate_limit);
#endif
    }
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    const double signed_enc_deg=encoder_signed_angle_deg(axis);
    double cage_lo_deg,cage_hi_deg;
    roll_hold_cage_bounds(axis,&cage_lo_deg,&cage_hi_deg);
    const double ins_ang_deg=(double)roll_input.angle[hold->attitude];
    const int enc_exceed=(signed_enc_deg>=cage_hi_deg)||(signed_enc_deg<=cage_lo_deg);
    const int ins_exceed=roll_input_usable(now,ROLL_TIMEOUT_MS,hold->attitude)&&
        (ins_ang_deg>=cage_hi_deg||ins_ang_deg<=cage_lo_deg);
    if(!hold->cage_active&&(enc_exceed||ins_exceed)){
        hold->cage_active=1u;
        hold->cage_limit_side=((enc_exceed?signed_enc_deg:ins_ang_deg)>=0.0)?TT_LIMIT_UPPER_ALARM:TT_LIMIT_LOWER_ALARM;
        hold->cage_quiet_ms=0u;
        hold->reason=TT_ROLL_HOLD_LIMIT_CAGED;
        hold->command=isfinite(speed.vel_dps)?
            fmaxf(-rate_limit,fminf(rate_limit,speed.vel_dps)):0.0f;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
        hold->rate_valid=0u;
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
        hold->attitude_integral=0.0f;
        hold->attitude_quiet_ms=0u;
#endif
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
        hold->rate_mismatch=0u;
#endif
#endif
#if TT_ROLL_HOLD_GYRO_DAMPING
        hold->gyro_filtered=0.0f;
        hold->gyro_valid=0u;
#endif
        roll_status_mask|=(uint8_t)(1u<<axis);
    }
    if(hold->cage_active){
        const double needed_enc_deg=(double)roll_axis_sign(hold->direction)*ins_ang_deg;
        const int ins_safe=roll_input_usable(now,ROLL_TIMEOUT_MS,hold->attitude)&&
            ins_ang_deg>cage_lo_deg&&ins_ang_deg<cage_hi_deg&&
            needed_enc_deg>cage_lo_deg&&needed_enc_deg<cage_hi_deg;
        const uint32_t recover_ms=roll_hold_cage_recover_ms(axis);
        if(fabs(signed_enc_deg)<=(double)TT_ROLL_HOLD_LIMIT_CAGE_ZERO_TOL_DEG&&ins_safe){
            if(hold->cage_quiet_ms<recover_ms)
                ++hold->cage_quiet_ms;
        }else{
            hold->cage_quiet_ms=0u;
        }
        if(hold->cage_quiet_ms>=recover_ms){
            /* 1 分钟内惯导姿态持续在 ±25° 以内，自动切回惯导稳定控制。 */
            const float angle=roll_input.angle[hold->attitude];
            const int wide=roll_wide_return(axis,hold->attitude);
            hold->cage_active=0u;
            hold->cage_limit_side=0u;
            hold->cage_quiet_ms=0u;
            hold->reason=TT_ROLL_HOLD_NONE;
            hold->previous_angle=angle;
            hold->attitude_turns=0;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
            hold->rate_valid=0u;
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
            hold->attitude_integral=0.0f;
            hold->attitude_quiet_ms=0u;
#endif
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
            hold->rate_mismatch=0u;
#endif
#endif
#if TT_ROLL_HOLD_GYRO_DAMPING
            hold->gyro_filtered=0.0f;
            hold->gyro_valid=0u;
#endif
            correction=roll_axis_sign(hold->direction)*(wide?roll_update_attitude(hold,angle):angle);
            hold->command=roll_handover_command(hold,&speed,now,rate_limit);
            roll_status_mask|=(uint8_t)(1u<<axis);
        }else{
            /* 超限后切换到编码器控制，平滑把框架拉回并保持在编码器 0 位。 */
            const float enc_err=-(float)signed_enc_deg;
            float desired=TT_ROLL_HOLD_LIMIT_CAGE_KP*enc_err;
#if TT_ROLL_HOLD_FAST_SETTLE
            const RollHoldRamp ramp=roll_hold_ramp(axis);
            const float brake_rate=sqrtf(ramp.brake*fabsf(enc_err));
            desired=fmaxf(-brake_rate,fminf(brake_rate,desired));
#endif
            const float limited=fmaxf(-rate_limit,fminf(rate_limit,desired));
            float step_limit=ROLL_RATE_STEP_DPS;
#if TT_ROLL_HOLD_FAST_SETTLE
            const int speeding_up=hold->command*limited>=0.0f&&fabsf(limited)>fabsf(hold->command);
            step_limit=(speeding_up?ramp.accel:ramp.slew)*.001f;
#elif TT_ROLL_HOLD_SINGLE_RAMP
            VelCtrl_Config_t config;
            VelCtrl_GetConfigAxis(axis,&config);
            step_limit=fminf(step_limit,config.acceleration*.001f);
#endif
            const float step=fmaxf(-step_limit,fminf(step_limit,limited-hold->command));
            hold->command+=step;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
            VelCtrl_SetStabilizationTargetAxis(axis,hold->command,0.0f,0.0f,0u);
            VelCtrl_SetStabilizationRateSpanAxis(axis,1u);
#elif TT_ROLL_HOLD_SINGLE_RAMP
            VelCtrl_SetShapedTargetAxis(axis,hold->command);
#else
            VelCtrl_SetTargetAxis(axis,hold->command);
#endif
            return;
        }
    }
#endif
    const float kp=0.1f*(float)hold->kp_tenths;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    const float raw_correction=correction;
    const float cross_tilt=fabsf(roll_input.angle[hold->attitude==TT_ROLL_HOLD_ROLL?
                                                  TT_ROLL_HOLD_PITCH:TT_ROLL_HOLD_ROLL]);
#endif
#if ROLL_HOLD_USE_PREVIEW
    /* Use the inner loop's filtered rate from the previous control tick. */
    const uint8_t preview_ms=roll_hold_preview_ms(axis);
    if(preview_ms&&hold->rate_valid&&
       now-hold->rate_tick<ROLL_RATE_FEEDBACK_FRESH_MS&&
       (roll_input.attitude_rate_mask&(1u<<hold->attitude))&&
       cross_tilt<=ROLL_RATE_FEEDBACK_FULL_DEG){
        const float correction_rate=roll_axis_sign(hold->direction)*hold->rate_feedback;
        const float distance=fabsf(correction);
        if(correction*correction_rate<0.0f&&distance<ROLL_RATE_PREVIEW_OFF_DEG){
            const float blend=fminf(1.0f,(ROLL_RATE_PREVIEW_OFF_DEG-distance)/
                                (ROLL_RATE_PREVIEW_OFF_DEG-ROLL_RATE_PREVIEW_FULL_DEG));
            /* Reduce the approach command without requesting a reversal. */
            const float preview_s=(float)preview_ms/1000.0f;
            const float remaining=fmaxf(0.0f,distance-blend*preview_s*fabsf(correction_rate));
            correction=copysignf(remaining,correction);
        }
    }
#endif
    float desired=kp*correction;
#if TT_ROLL_HOLD_NEAR_LEVEL_BOOST
    /* Speed up small-error recovery while preserving in-band gain Kp and smoothly
     * tapering the differential slope from boost back to Kp at ROLL_LEVEL_BOOST_OFF_DEG,
     * eliminating the zero-slope flat plateau in mid-small errors. */
    const float error_deg=fabsf(correction);
    const float boost=0.1f*(float)hold->tuning.boost_tenths;
    if(boost>kp&&error_deg>ROLL_LEVEL_BAND_DEG){
        const float span_deg=ROLL_LEVEL_BOOST_OFF_DEG-ROLL_LEVEL_BAND_DEG;
        const float u=fminf(1.0f,(error_deg-ROLL_LEVEL_BAND_DEG)/span_deg);
        const float extra_rate=(boost-kp)*span_deg*(u-0.5f*u*u);
        desired+=copysignf(extra_rate,correction);
    }
#endif
#if TT_ROLL_HOLD_GYRO_DAMPING
    desired+=roll_gyro_damping(hold,now);
#endif
#if TT_ROLL_HOLD_FAST_SETTLE
    const RollHoldRamp ramp=roll_hold_ramp(axis);
    /* Use half of the available command deceleration as braking reserve. */
    const float brake_rate=sqrtf(ramp.brake*fabsf(correction));
    desired=fmaxf(-brake_rate,fminf(brake_rate,desired));
#endif
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK && TT_ROLL_HOLD_ATTITUDE_INTEGRAL
    /* Apply bounded outer-loop bias compensation AFTER brake clamping so it holds
     * steady-state gyro bias / Earth-rate offset even at exact 0.000° level. */
    const int attitude_saturated=fabsf(desired+hold->attitude_integral)>=rate_limit;
    desired+=hold->attitude_integral;
#endif
    const float limited=fmaxf(-rate_limit,fminf(rate_limit,desired));
    float step_limit=ROLL_RATE_STEP_DPS;
#if TT_ROLL_HOLD_FAST_SETTLE
    const int speeding_up=hold->command*limited>=0.0f&&fabsf(limited)>fabsf(hold->command);
    step_limit=(speeding_up?ramp.accel:ramp.slew)*.001f;
#elif TT_ROLL_HOLD_SINGLE_RAMP
    VelCtrl_Config_t config;
    VelCtrl_GetConfigAxis(axis,&config);
    step_limit=fminf(step_limit,config.acceleration*.001f);
#endif
    const float step=fmaxf(-step_limit,fminf(step_limit,limited-hold->command));
    hold->command+=step;
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
    float weight=isfinite(cross_tilt)?
        fmaxf(0.0f,fminf(1.0f,(ROLL_RATE_FEEDBACK_OFF_DEG-cross_tilt)/
                              (ROLL_RATE_FEEDBACK_OFF_DEG-ROLL_RATE_FEEDBACK_FULL_DEG))):0.0f;
    const uint8_t fresh_rate=(uint8_t)(weight>0.0f&&
        now-roll_input.tick<ROLL_RATE_FEEDBACK_FRESH_MS&&
        (roll_input.attitude_rate_mask&(1u<<hold->attitude))&&
        (!hold->rate_valid||roll_input.sequence!=hold->rate_seq));
    uint16_t rate_span=0u;
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
    if(weight==0.0f||!hold->rate_valid||now-hold->rate_tick>=ROLL_RATE_FEEDBACK_FRESH_MS)
        hold->rate_mismatch=0u;
#endif
    if(weight==0.0f){
        hold->rate_valid=0u;
        gyro_filter_reset_state(axis);
    }else if(fresh_rate){
        const uint32_t span_ticks=hold->rate_valid?(roll_input.tick-hold->rate_tick):1u;
        rate_span=span_ticks==0u?1u:(span_ticks>20u?20u:(uint16_t)span_ticks);
        const float attitude_rate=gyro_filter_apply(axis,roll_input.attitude_rate_dps[hold->attitude]);
        hold->rate_feedback=hold->rate_valid?hold->rate_feedback+
            ROLL_RATE_FEEDBACK_ALPHA*(attitude_rate-hold->rate_feedback):attitude_rate;
        hold->rate_tick=roll_input.tick;
        hold->rate_seq=roll_input.sequence;
        hold->rate_valid=1u;
    }

    if(!hold->rate_valid)weight=0.0f;
    const uint32_t rate_age=hold->rate_valid?now-hold->rate_tick:0u;
    if(rate_age>=ROLL_TIMEOUT_MS){
        stop_axis_on_fault(axis,ROLL_HOLD_STOPPED_ON_FAULT);
        roll_hold_exit(axis,TT_ROLL_HOLD_INS_LOST);
        stab_pid_status_mask|=(uint8_t)(1u<<axis);
        return;
    }
    /* Tolerate serial jitter at a fixed I rate. A stale gyro can hold P/D, but not add I. */
    const uint8_t hold_integrator=(uint8_t)(weight>0.0f&&rate_age>=ROLL_RATE_FEEDBACK_FRESH_MS);
#if TT_ROLL_HOLD_ATTITUDE_INTEGRAL
    if(weight>=1.0f&&hold->rate_valid&&!hold_integrator&&
       fabsf(raw_correction)<=ROLL_ATTITUDE_I_ZONE_DEG&&
       fabsf(hold->rate_feedback)<=ROLL_ATTITUDE_I_RATE_DPS){
        if(hold->attitude_quiet_ms<ROLL_ATTITUDE_I_DWELL_MS){
            ++hold->attitude_quiet_ms;
        }else{
            const float di=ROLL_ATTITUDE_KI*raw_correction*0.001f;
            if(!attitude_saturated||(di*hold->attitude_integral)<0.0f){
                hold->attitude_integral=fmaxf(-ROLL_ATTITUDE_I_LIMIT_DPS,
                    fminf(ROLL_ATTITUDE_I_LIMIT_DPS,hold->attitude_integral+di));
            }
        }
    }else{
        hold->attitude_quiet_ms=0u;
        if(weight==0.0f)hold->attitude_integral=0.0f;
    }
#endif
    /* Axis motion along a positive command reduces the signed attitude error. */
    const float inertial=-roll_axis_sign(hold->direction)*hold->rate_feedback;
#if TT_ROLL_HOLD_GYRO_SIGN_CHECK
    /* Brief gaps keep the candidate, but only a fresh conflicting sample confirms it. */
    if(fresh_rate){
        if(inertial*speed.vel_dps<0.0f&&
           fabsf(inertial)>ROLL_RATE_MISMATCH_DPS&&fabsf(speed.vel_dps)>ROLL_RATE_MISMATCH_DPS){
            if(!hold->rate_mismatch){
                hold->mismatch_since=hold->rate_tick;
                hold->rate_mismatch=1u;
            }else if(hold->rate_tick-hold->mismatch_since>=ROLL_RATE_MISMATCH_MS){
                stop_axis_on_fault(axis,ROLL_HOLD_STOPPED_ON_FAULT);
                roll_auto_suppressed[axis]=1u;
                roll_hold_exit(axis,TT_ROLL_HOLD_LIMITS_OR_PROTECTION);
                stab_pid_status_mask|=(uint8_t)(1u<<axis);
                return;
            }
        }else hold->rate_mismatch=0u;
    }
#endif
    VelCtrl_SetStabilizationTargetAxis(axis,hold->command,inertial,weight,hold_integrator);
    VelCtrl_SetStabilizationRateSpanAxis(axis,rate_span);
#elif TT_ROLL_HOLD_SINGLE_RAMP
    VelCtrl_SetShapedTargetAxis(axis,hold->command);
#else
    VelCtrl_SetTargetAxis(axis,hold->command);
#endif
}

static void roll_try_start_axis(uint8_t axis,uint32_t now,uint8_t direction)
{
    if(!ROLL_HOLD_SUPPORTED||!roll_axis_allowed(axis)||roll_hold_owns_axis(axis)||
       storage_busy||dir_probe_reply[axis].state==1u)return;
    RollHold *const hold=&roll_holds[axis];
    if(direction!=1u&&direction!=2u)return;
    if(roll_axis_locked(axis)||roll_ready_ms[hold->attitude]<ROLL_READY_MS||
       roll_limit_inhibit(axis)||FPGA_IO_Fault()||!FPGA_IO_DirectionsMatchedAxis(axis)||
       axis_enabled_or_pending(axis))return;
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
    {
        double lo_deg,hi_deg;
        roll_hold_cage_bounds(axis,&lo_deg,&hi_deg);
        const double enc_deg=encoder_signed_angle_deg(axis);
        if(enc_deg<=lo_deg||enc_deg>=hi_deg)return;
    }
#endif
    roll_auto_last_try[axis]=now?now:1u;
    TT_Event ev;
    memset(&ev,0,sizeof(ev));
    ev.kind=0xe0u;
    ev.selector=TT_ROLL_HOLD_START;
    ev.axis=(uint8_t)(axis+1u);
    ev.enabled=direction;
    ev.attitude=hold->attitude;
    ev.roll_hold_protocol=4u;
    ev.roll_hold_rate_tenths=hold->rate_limit_tenths;
    ev.roll_hold_kp_tenths=hold->kp_tenths;
    roll_hold_request(&ev);
}

static void roll_auto_start_step(uint8_t axis,uint32_t now)
{
    if(!roll_auto_start_enabled||roll_auto_suppressed[axis]||roll_hold_owns_axis(axis))return;
    if(!roll_auto_boot_ready){
        if((uint32_t)(now-roll_auto_boot_tick)<ROLL_AUTO_BOOT_DELAY_MS)return;
        roll_auto_boot_ready=1u;
    }
    if(roll_auto_last_try[axis]!=0u&&(uint32_t)(now-roll_auto_last_try[axis])<ROLL_AUTO_RETRY_MS)return;
    roll_try_start_axis(axis,now,roll_holds[axis].saved_direction);
}

static void handle_hw_reset_button(uint32_t now)
{
    for(uint8_t a=0u;a<=2u;a=(uint8_t)(a+2u)){
        RollHold *const hold=&roll_holds[a];
        /* 仅对已退出稳台的轴执行故障清除与重新投入；正在稳台中的轴严格保持原状态不动。 */
        if(roll_hold_owns_axis(a))continue;
        cancel_queued_axis(a,0);
        if(dir_probe_reply[a].state==VEL_DIR_PROBE_RUNNING)VelCtrl_AbortDirectionProbeAxis(a);
        VelCtrl_SetTargetAxis(a,0.0f);
        VelCtrl_EnableAxis(a,0u);
        PosCtrl_ClearDirectFaultAxis(a);
        if(protection[a].alarm!=TT_PROTECTION_NO_ALARM){
            protection[a].alarm=TT_PROTECTION_NO_ALARM;
            protection[a].trip_value=0u;
            protection_status_pending|=(uint8_t)(1u<<a);
        }
        if(angle_limit[a].alarm!=TT_LIMIT_NO_ALARM||angle_limit[a].recovery_armed){
            angle_limit[a].alarm=TT_LIMIT_NO_ALARM;
            angle_limit[a].recovery_armed=0u;
            limit_status_pending|=(uint8_t)(1u<<a);
        }
        axis_state[a].last_error=0u;
        axis_state[a].speed_stable_ms=0u;
        hold->state=TT_ROLL_HOLD_OFF;
        hold->reason=TT_ROLL_HOLD_NONE;
        roll_auto_suppressed[a]=0u;
        parameter_pending|=(uint8_t)(1u<<a);
        roll_status_mask|=(uint8_t)(1u<<a);
        stab_pid_status_mask|=(uint8_t)(1u<<a);
        const uint8_t dir=(hold->saved_direction==1u||hold->saved_direction==2u)?
            hold->saved_direction:hold->direction;
        roll_try_start_axis(a,now,dir);
    }
}

static void poll_hw_reset_button(uint32_t now)
{
    FPGA_IO_DigitalSnapshot_t digital;
    FPGA_IO_GetDigitalSnapshot(&digital);
    if(!digital.valid){
        hw_reset_high_ms=0u;
        hw_reset_low_ms=0u;
        return;
    }
    if(digital.din_filtered&HW_RESET_DIN_BIT){
        hw_reset_low_ms=0u;
        if(hw_reset_boot_seen_idle&&!hw_reset_latched){
            if(hw_reset_high_ms<HW_RESET_DEBOUNCE_MS)++hw_reset_high_ms;
            if(hw_reset_high_ms>=HW_RESET_DEBOUNCE_MS){
                hw_reset_latched=1u;
                handle_hw_reset_button(now);
            }
        }
    }else{
        hw_reset_high_ms=0u;
        if(hw_reset_low_ms<HW_RESET_DEBOUNCE_MS)++hw_reset_low_ms;
        if(hw_reset_low_ms>=HW_RESET_DEBOUNCE_MS){
            hw_reset_boot_seen_idle=1u;
            hw_reset_latched=0u;
        }
    }
}

static void roll_hold_tick(uint32_t now)
{
    for(uint8_t attitude=TT_ROLL_HOLD_ROLL;attitude<=TT_ROLL_HOLD_PITCH;++attitude){
        if(ROLL_HOLD_SUPPORTED&&roll_input_usable(now,ROLL_READY_SAMPLE_AGE_MS,attitude)){
            if(roll_ready_ms[attitude]<ROLL_READY_MS)++roll_ready_ms[attitude];
        }else{
            roll_ready_ms[attitude]=0u;
        }
    }
    const uint8_t lock_mask=(uint8_t)((roll_axis_locked(0u)?1u:0u)|(roll_axis_locked(2u)?4u:0u));
    if(lock_mask!=roll_last_lock_mask){
        roll_last_lock_mask=lock_mask;
        stab_pid_status_mask|=0x05u;
    }
    roll_hold_control(0u,now);
    roll_hold_control(2u,now);
    roll_auto_start_step(0u,now);
    roll_auto_start_step(2u,now);
}

static void apply_command(unsigned a,const TT_AxisCommand *c,const VelCtrl_Status_t *vc,
                          const PosCtrl_Status_t *pc){
    AxisState *s=&axis_state[a];const uint8_t op=c->opcode;
    if(!op)return;
    if(a<3u&&!roll_auto_suppressed[a]){
        roll_auto_suppressed[a]=1u;
        stab_pid_status_mask|=(uint8_t)(1u<<a);
    }
    if(safe_command(op)){
        if(roll_hold_owns_axis(a))roll_hold_exit(a,TT_ROLL_HOLD_NONE);
        finish_overshoot((uint8_t)a,TT_OVERSHOOT_INTERRUPTED);
        VelCtrl_SetTargetAxis((uint8_t)a,0);VelCtrl_EnableAxis((uint8_t)a,0);s->speed_stable_ms=0;
        angle_limit[a].recovery_armed=0u;
    }
    else if(op==0x64){
        if(!vc->enabled){
            if(roll_axis_locked((uint8_t)a)){reject_axis(a,LOCK_INTERLOCK_FAULT);return;}
            PosCtrl_ClearDirectFaultAxis((uint8_t)a);
            const float angle=(float)((double)FPGA_IO_ENC_Position((uint8_t)a)*360.0/33554432.0);
            PosCtrl_SetTargetPosAxis((uint8_t)a,angle);VelCtrl_SetTargetAxis((uint8_t)a,0);
            const int rc=VelCtrl_EnableAxis((uint8_t)a,1);
            if(rc){reject_axis(a,rc==VEL_CTRL_ENABLE_FEEDBACK_INVALID?4u:(a==0&&!VEL_CTRL_CH0_OUTPUT_CONFIRMED?10u:8u));return;}
            if(protection[a].alarm!=TT_PROTECTION_NO_ALARM){
                protection[a].alarm=TT_PROTECTION_NO_ALARM;
                protection[a].trip_value=0u;
                protection_status_pending|=(uint8_t)(1u<<a);
                parameter_pending|=(uint8_t)(1u<<a);
            }
            if(angle_limit[a].alarm!=TT_LIMIT_NO_ALARM){
                angle_limit[a].recovery_armed=1u;
                angle_limit[a].recovery_best_count=angle_limit[a].angle_count;
                s->velocity_mode=1u;
            }
            s->speed_stable_ms=0;
        }
    }else if(op==0x61||op==0x63){
        const int waiting_for_hold=capture.state==1&&capture.axis==a&&capture.mode==TT_CAPTURE_CH0_HOLD;
        if((capture.state==1||capture.state==2)&&capture.axis==a&&!waiting_for_hold)capture.state=3;
        const float target=position_target((uint8_t)a,c);
        start_overshoot((uint8_t)a,target,pc);
        PosCtrl_SetVMaxAxis((uint8_t)a,c->p2);PosCtrl_SetTargetPosAxis((uint8_t)a,target);s->velocity_mode=0;s->motion_mode=0;++s->revision;parameter_pending|=(uint8_t)(1u<<a);
        if(waiting_for_hold){
            capture.hold_tracking=0;
            fill_parameters(a,&capture.params);
        }
    }else{
        finish_overshoot((uint8_t)a,TT_OVERSHOOT_INTERRUPTED);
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
    const uint32_t now=App_Timer1_GetTick();
    measure_overshoot(0u,now);
    measure_overshoot(2u,now);
    urgent_stop_mask=0;
    if(roll_stop_mask){
        const uint8_t requested=roll_stop_mask;
        roll_stop_mask=0u;
        for(a=0;a<3;a+=2u){
            const uint8_t mask=(uint8_t)(1u<<a);
            if(!(requested&mask))continue;
            if(roll_hold_owns_axis(a))stop|=mask;
            else{
                roll_holds[a].state=TT_ROLL_HOLD_OFF;
                roll_holds[a].reason=TT_ROLL_HOLD_NONE;
            }
            roll_auto_suppressed[a]=1u;
            roll_status_mask|=mask;
            stab_pid_status_mask|=mask;
        }
    }
    for(a=0;a<3;++a)if(controlled(a)&&(stop&(1u<<a))){
        const TT_AxisCommand stop_command={0x62,0.0f,0.0f};
        apply_command(a,&stop_command,0,0);
    }
    monitor_protection(0u);
    monitor_protection(2u);
    monitor_angle_limit(0u);
    monitor_angle_limit(2u);
    roll_update_standstill(0u,now);
    roll_update_standstill(2u,now);
    for(a=0u;a<=2u;a+=2u){
        if(!roll_hold_owns_axis(a)&&roll_axis_locked((uint8_t)a)){
            if(axis_enabled_or_pending((uint8_t)a))stop_axis_on_lock((uint8_t)a);
            if(dir_probe_reply[a].state==VEL_DIR_PROBE_RUNNING)VelCtrl_AbortDirectionProbeAxis((uint8_t)a);
        }
    }
    poll_hw_reset_button(now);
    roll_hold_tick(now);
    if(queue_read==queue_write)return;
    e=queue[queue_read];queue_read=(uint8_t)((queue_read+1u)%COMMAND_QUEUE_SIZE);
    if(e.kind==0xe0u){roll_hold_request(&e);return;}
    if(e.kind==0xc3||e.kind==0xd9){
        TT_LimitReply *const reply=reserve_limit_reply(&e);
        if(reply!=NULL){
            const uint8_t result=apply_limit_request(&e);
            fill_limit_reply(reply,e.axis,e.limit_request_id,result);
        }
        return;
    }
    if(e.kind==0xc4||e.kind==0xdb){
        TT_ProtectionReply *const reply=reserve_protection_reply(&e);
        if(reply!=NULL){
            const uint8_t result=apply_protection_request(&e);
            fill_protection_reply(reply,e.axis,e.protection_request_id,result);
        }
        return;
    }
    if(e.kind==0xc5){
        const uint8_t result=(e.axis==1u||e.axis==3u)?
            gyro_filter_configure((uint8_t)(e.axis-1u),e.selector,e.enabled,e.filter_freq_hz):
            TT_FILTER_INVALID_AXIS;
        queue_filter_reply(e.axis,0u,result);
        return;
    }
    if(e.kind==0xe7){
        const uint8_t result=(e.axis==1u||e.axis==3u)?TT_FILTER_OK:TT_FILTER_INVALID_AXIS;
        queue_filter_reply(e.axis,e.filter_request_id,result);
        return;
    }
    if(e.kind==0xc8||e.kind==0xc9||e.kind==0xdd){
        TT_DirectionReply *const reply=reserve_direction_reply(&e);
        if(reply!=NULL){
            const uint8_t result=apply_direction_request(&e);
            fill_direction_reply(reply,&e,result);
        }
        return;
    }
    if(e.kind==0xe6){
        if(e.axis!=1u&&e.axis!=3u)return;
        const uint8_t axis=(uint8_t)(e.axis-1u);
        TT_DirProbeStatus *const r=&dir_probe_reply[axis];
        memset(r,0,sizeof(*r));
        r->axis=axis;
        r->request_id=e.direction_request_id;
        r->da_dir=FPGA_IO_DirectionAxis(axis,0u);
        r->meas_dir=FPGA_IO_DirectionAxis(axis,1u);
        if(e.selector==1u){
            if(!storage_busy&&!roll_hold_owns_axis(axis)&&!roll_axis_locked(axis)&&
               VelCtrl_StartDirectionProbeAxis(axis,e.direction_request_id)==0){
                r->state=VEL_DIR_PROBE_RUNNING;
                const uint8_t att=roll_holds[axis].attitude;
                const uint32_t now_tick=App_Timer1_GetTick();
                const float ins_ang=roll_input.angle[att];
                if(roll_input.have_frame&&now_tick-roll_input.tick<ROLL_TIMEOUT_MS&&isfinite(ins_ang)){
                    dir_probe_start_ins[axis]=ins_ang;
                    dir_probe_start_ins_valid[axis]=1u;
                }else{
                    dir_probe_start_ins_valid[axis]=0u;
                }
            }else{
                r->state=VEL_DIR_PROBE_REJECTED;
            }
        }else{
            if(e.selector==2u)VelCtrl_AbortDirectionProbeAxis(axis);
            VelCtrl_DirProbe_t dp;
            VelCtrl_GetDirectionProbeAxis(axis,&dp);
            r->state=dp.state;r->delta_deg=dp.delta_deg;r->peak_v=dp.peak_v;r->elapsed_ms=dp.elapsed_ms;
        }
        dir_probe_status_mask|=(uint8_t)(1u<<axis);
        return;
    }
    if(e.kind==0xc7){
        TT_ZeroReply *const reply=reserve_zero_reply(&e);
        if(reply!=NULL)reply->result=apply_mechanical_zero(e.axis);
        return;
    }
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
        const int is_stab_pid=(e.kind==0xd3&&(e.selector==4u||e.selector==5u||e.selector==6u));
        if(roll_hold_owns_axis(a)&&!is_stab_pid){reject_axis(a,ROLL_HOLD_OWNS_AXIS);return;}
        if((capture.state==1||capture.state==2)&&capture.axis==a){reject_axis(a,12u);parameter_pending|=(uint8_t)(1u<<a);return;}
        if(e.kind==0xd1&&(e.selector==6||e.selector==7)){VelCtrl_Status_t v;VelCtrl_GetStatusAxis((uint8_t)a,&v);if(v.enabled){reject_axis(a,11u);return;}}
        if(e.kind==0xd1){
            switch(e.selector){case 1:rc=PosCtrl_SetVMaxAxis((uint8_t)a,e.value);break;case 2:rc=PosCtrl_SetAccAxis((uint8_t)a,e.value);break;case 3:rc=PosCtrl_SetDecAxis((uint8_t)a,e.value);break;case 4:rc=PosCtrl_SetJerkAxis((uint8_t)a,e.value);break;case 5:rc=VelCtrl_SetAccelerationAxis((uint8_t)a,e.value);break;case 6:rc=VelCtrl_SetJerkAxis((uint8_t)a,e.value);break;case 7:if(e.value==0.f||e.value==1.f)rc=VelCtrl_SetShapeAxis((uint8_t)a,(uint8_t)e.value);break;default:break;}
        }else{
            if(!isfinite(e.pid[0])||!isfinite(e.pid[1])||!isfinite(e.pid[2])||e.pid[0]<0||e.pid[1]<0||e.pid[2]<0||e.pid[0]>10000||e.pid[1]>10000||e.pid[2]>10000){reject_axis(a,2u);return;}
            if(PosCtrl_DirectAxis((uint8_t)a)&&e.selector==1u){reject_axis(a,16u);return;}
            if(e.selector==1)rc=PosCtrl_SetPidPAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            else if(e.selector==2)rc=VelCtrl_SetPidAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
            else if(e.kind==0xd3&&e.selector==4u){
                rc=VelCtrl_SetStabilizationPidAxis((uint8_t)a,e.pid[0],e.pid[1],e.pid[2]);
                if(!rc)stab_pid_status_mask|=(uint8_t)(1u<<a);
            }
            else if(e.kind==0xd3&&e.selector==5u){
                const int ok_deg=isfinite(e.pid[0])&&(e.pid[0]==0.0f||(e.pid[0]>=5.0f&&e.pid[0]<=65.0f));
                const int ok_rec=isfinite(e.pid[1])&&(e.pid[1]==0.0f||(e.pid[1]>=1.0f&&e.pid[1]<=600.0f));
                const int ok_auto=isfinite(e.pid[2])&&(e.pid[2]==0.0f||e.pid[2]==1.0f||e.pid[2]==2.0f);
                if(ok_deg&&ok_rec&&ok_auto&&(e.pid[0]>=5.0f||e.pid[1]>=1.0f||e.pid[2]>=1.0f)){
                    if(e.pid[0]>=5.0f)roll_holds[a].cage_limit_deg=(uint8_t)(e.pid[0]+0.5f);
                    if(e.pid[1]>=1.0f)roll_holds[a].cage_recover_s=(uint16_t)(e.pid[1]+0.5f);
                    if(e.pid[2]==1.0f){
                        roll_auto_start_enabled=0u;
                        stab_pid_status_mask|=0x05u;
                    }else if(e.pid[2]==2.0f){
                        roll_auto_start_enabled=1u;
                        /* 勾选“上电自动进入稳台”时不立即给静止轴上电，避免调试/存 Flash 时意外启动；
                         * 下次上电自动生效，或手动投入稳台后接管恢复重投。 */
                        if(!roll_hold_owns_axis(0u))roll_auto_suppressed[0]=1u;
                        if(!roll_hold_owns_axis(2u))roll_auto_suppressed[2]=1u;
                        stab_pid_status_mask|=0x05u;
                    }else{
                        stab_pid_status_mask|=(uint8_t)(1u<<a);
                    }
                    rc=0;
                }
            }
            else if(e.kind==0xd3&&e.selector==6u){
                if(e.pid[0]==0.0f||e.pid[0]==1.0f){
                    telemetry_1k_enabled=(uint8_t)(e.pid[0]>=0.5f?1u:0u);
                    stab_pid_status_mask|=0x05u;
                    rc=0;
                }
            }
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
        error=validate_command(a,&e.command[a],&vc[a],&pc[a]);
        if(error){
            reject_axis(a,error);
            if(error==ANGLE_LIMIT_REJECTED||error==ANGLE_LIMIT_FEEDBACK_ERROR||
               error==PROTECTION_TRIPPED||error==DIRECTION_UNMATCHED)
                parameter_pending|=(uint8_t)(1u<<a);
            invalid=1;
        }
    }if(invalid)return;}
    for(a=0;a<3;++a)
		if(controlled(a))
		apply_command(a,&e.command[a],&vc[a],&pc[a]);
}
void Binary_BeforeControl(uint8_t *mode){if(mode)axis_state[2].velocity_mode=*mode;Binary_BeforeControlAxes();if(mode)*mode=axis_state[2].velocity_mode;}
static int32_t scale(float value){double v;if(!isfinite(value))return 0;v=round((double)value*100000.0);if(v>2147483647.0)v=2147483647.0;if(v< -2147483648.0)v= -2147483648.0;return (int32_t)v;}
static int32_t encode_single_turn_1e4(uint32_t position,uint8_t enc_bits)
{
    const uint32_t modulo=1u<<enc_bits;
    const uint32_t wrapped=position&(modulo-1u);
    uint32_t scaled=(uint32_t)(((uint64_t)wrapped*3600000ull+(1ull<<(enc_bits-1u)))>>enc_bits);
    if(scaled>=3600000u)scaled%=3600000u; /* 过0/360边界回绕到[0, 360°) */
    return (int32_t)scaled;
}

static uint8_t control_board_limit_lock_mask(void)
{
    uint8_t mask=0u;
    static const uint8_t axes[2]={0u,2u};
    static const uint8_t upper_bits[2]={TT_CB_STATUS_INNER_UPPER_OK,TT_CB_STATUS_OUTER_UPPER_OK};
    static const uint8_t lower_bits[2]={TT_CB_STATUS_INNER_LOWER_OK,TT_CB_STATUS_OUTER_LOWER_OK};
    for(unsigned idx=0u;idx<2u;++idx){
        const uint8_t axis=axes[idx];
        const double signed_deg=encoder_signed_angle_deg(axis);
        const AngleLimit *const limit=&angle_limit[axis];
#if ROLL_HOLD_LIMIT_CAGE_SUPPORTED
        const RollHold *const hold=&roll_holds[axis];
        const int cage_upper=hold->cage_active&&hold->cage_limit_side==TT_LIMIT_UPPER_ALARM;
        const int cage_lower=hold->cage_active&&hold->cage_limit_side==TT_LIMIT_LOWER_ALARM;
#else
        const int cage_upper=0;
        const int cage_lower=0;
#endif
        const int upper_alarm=((limit->flags&TT_LIMIT_UPPER)?
            (limit->alarm==TT_LIMIT_UPPER_ALARM):(signed_deg>=CONTROL_BOARD_DEFAULT_LIMIT_DEG))||cage_upper;
        const int lower_alarm=((limit->flags&TT_LIMIT_LOWER)?
            (limit->alarm==TT_LIMIT_LOWER_ALARM):(signed_deg<=-CONTROL_BOARD_DEFAULT_LIMIT_DEG))||cage_lower;
        if(!upper_alarm)mask|=upper_bits[idx];
        if(!lower_alarm)mask|=lower_bits[idx];
    }
    FPGA_IO_DigitalSnapshot_t digital;
    FPGA_IO_GetDigitalSnapshot(&digital);
    if(digital.valid){
        if(digital.din_filtered&(1u<<1))mask|=TT_CB_STATUS_INNER_UNLOCKED;
        if(digital.din_filtered&(1u<<5))mask|=TT_CB_STATUS_OUTER_UNLOCKED;
    }
    return mask;
}

static uint32_t encode_single_turn_1e7(uint32_t position,uint8_t enc_bits)
{
    const uint32_t modulo=1u<<enc_bits;
    const uint32_t wrapped=position&(modulo-1u);
    uint64_t scaled=((uint64_t)wrapped*3600000000ull+(1ull<<(enc_bits-1u)))>>enc_bits;
    if(scaled>=3600000000ull)scaled-=3600000000ull; /* 回绕到 [0, 360°) */
    return (uint32_t)scaled;
}

static void fill_telemetry_snapshot(uint32_t now,const VelCtrl_Status_t vc[3],uint8_t counter,TT_Telemetry1k *t)
{
    const uint8_t ins_valid=(uint8_t)(roll_input.have_frame&&now-roll_input.tick<ROLL_TIMEOUT_MS);
    t->tick=now;
    for(unsigned i=0u;i<3u;++i)t->gyro_dps[i]=roll_input.have_frame?roll_input.gyro_dps[i]:0.0f;
    t->roll_deg=roll_input.have_frame?roll_input.angle[TT_ROLL_HOLD_ROLL]:0.0f;
    t->pitch_deg=roll_input.have_frame?roll_input.angle[TT_ROLL_HOLD_PITCH]:0.0f;
    t->encoder_1e7[0]=encode_single_turn_1e7(FPGA_IO_ENC_Position(0u),bits[0]);
    t->encoder_1e7[1]=encode_single_turn_1e7(FPGA_IO_ENC_Position(2u),bits[2]);
    t->da_v[0]=FPGA_IO_DAC_Voltage(0u,vc[0].out_v);
    t->da_v[1]=FPGA_IO_DAC_Voltage(2u,vc[2].out_v);
    t->counter=counter;
    t->nav_status=roll_input.status;
    t->ins_sequence=roll_input.sequence;
    t->flags=(uint8_t)((ins_valid?TT_TELEMETRY_INS_VALID:0u)|
                       (vc[0].enabled?TT_TELEMETRY_CH0_ENABLED:0u)|
                       (vc[2].enabled?TT_TELEMETRY_CH2_ENABLED:0u));
}

static uint16_t build_telemetry_1k(uint32_t now,const VelCtrl_Status_t vc[3])
{
    TT_Telemetry1k t;
    fill_telemetry_snapshot(now,vc,telemetry_counter,&t);
    TT_EncodeTelemetry1k(telemetry_packet,&t);
    return TT_TELEMETRY_1K_SIZE;
}

static uint8_t control_board_axis_stabilizing(unsigned axis,const VelCtrl_Status_t *vc)
{
    return (uint8_t)(roll_holds[axis].state==TT_ROLL_HOLD_ACTIVE&&vc->enabled?1u:0u);
}

static void send_control_board_status(uint32_t now,const VelCtrl_Status_t vc[3])
{
    const int ins_due=(now-last_ins_status_tx_tick)>=CONTROL_BOARD_STATUS_INS_PERIOD_MS;
    const int net_due=(now-last_net_status_tx_tick)>=CONTROL_BOARD_STATUS_NET_PERIOD_MS;
    /* RS422_1：量产默认 115200 bps 仅每秒发 15B AA AA DD 状态帧；
     * 调试开启 telemetry_1k_enabled 后动态切 921600 bps，每 1ms 发 49B EB 90 31 + 1Hz AA AA DD。 */
    if(!Uart_tx_busy(UART_NET_STATUS_PORT)){
        if(telemetry_1k_applied_baud!=telemetry_1k_enabled){
#if !defined(TT_HOST_TEST)
            Uart_SetBaudRate(UART_NET_STATUS_PORT,telemetry_1k_enabled?921600u:115200u);
#endif
            telemetry_1k_applied_baud=telemetry_1k_enabled;
        }else{
            uint16_t length=telemetry_1k_enabled?build_telemetry_1k(now,vc):0u;
            if(net_due){
                const TT_ControlBoardStatus status={
                    .inner_enabled=control_board_axis_stabilizing(0u,&vc[0]),
                    .outer_enabled=control_board_axis_stabilizing(2u,&vc[2]),
                    .limit_lock_mask=control_board_limit_lock_mask(),
                    .inner_angle_1e4=encode_single_turn_1e4(FPGA_IO_ENC_Position(0u),bits[0]),
                    .outer_angle_1e4=encode_single_turn_1e4(FPGA_IO_ENC_Position(2u),bits[2]),
                };
                TT_EncodeControlBoardStatus(telemetry_packet+length,&status);
                length=(uint16_t)(length+TT_CONTROL_BOARD_STATUS_SIZE);
            }
            if(length>0u&&Uart_try_send(UART_NET_STATUS_PORT,telemetry_packet,length)){
                if(telemetry_1k_enabled)++telemetry_counter;
                if(net_due){
                    last_net_status_tx_tick+=CONTROL_BOARD_STATUS_NET_PERIOD_MS;
                    if(now-last_net_status_tx_tick>2000u)last_net_status_tx_tick=now;
                }
            }
        }
    }
    if(!ins_due)return;

    const TT_ControlBoardStatus status={
        .inner_enabled=control_board_axis_stabilizing(0u,&vc[0]),
        .outer_enabled=control_board_axis_stabilizing(2u,&vc[2]),
        .limit_lock_mask=control_board_limit_lock_mask(),
        .inner_angle_1e4=encode_single_turn_1e4(FPGA_IO_ENC_Position(0u),bits[0]),
        .outer_angle_1e4=encode_single_turn_1e4(FPGA_IO_ENC_Position(2u),bits[2]),
    };
    TT_EncodeControlBoardStatus(control_board_status_frame,&status);
    if(!Uart_tx_busy(UART_INS_STATUS_PORT)){
        if(Uart_try_send(UART_INS_STATUS_PORT,control_board_status_frame,TT_CONTROL_BOARD_STATUS_SIZE)){
            last_ins_status_tx_tick+=CONTROL_BOARD_STATUS_INS_PERIOD_MS;
            if(now-last_ins_status_tx_tick>100u)last_ins_status_tx_tick=now;
        }
    }
}

static void after_control(int legacy_debug){
    uint32_t now=App_Timer1_GetTick();unsigned a;VelCtrl_Status_t vc[3];PosCtrl_Status_t pc[3];
    memset(vc,0,sizeof(vc));memset(pc,0,sizeof(pc));if(history_count<1000)++history_count;
    for(a=0;a<3;++a)if(controlled(a)){
        AxisState *s=&axis_state[a];VelCtrl_GetStatusAxis((uint8_t)a,&vc[a]);PosCtrl_GetStatusAxis((uint8_t)a,&pc[a]);
        update_overshoot_settling((uint8_t)a,&vc[a],&pc[a]);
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
        int moving=fabsf(controlled(a)?vc[a].vel_dps:instantaneous[a])>STOP_SPEED_DPS;
        if(moving&&controlled(a)&&zero_uses_native_biss_count((uint8_t)a)&&!roll_hold_owns_axis(a)&&
           roll_native_stopped((uint8_t)a,&vc[a],&pc[a],axis_state[a].velocity_mode))moving=0;
        if(moving)feedback.status[a]|=16;
        if(controlled(a)){
            AxisState *s=&axis_state[a];if(vc[a].enabled)feedback.status[a]|=32;
            if(pc[a].direct_fault||vc[a].reverse_fault||!FPGA_IO_DirectionsMatchedAxis((uint8_t)a))feedback.status[a]|=128;
            VelCtrl_DirProbe_t dp;VelCtrl_GetDirectionProbeAxis((uint8_t)a,&dp);
            if(dp.completed_flag){
                VelCtrl_ClearDirectionProbeCompletedAxis((uint8_t)a);
                TT_DirProbeStatus *const r=&dir_probe_reply[a];
                r->axis=(uint8_t)a;r->state=dp.state;r->delta_deg=dp.delta_deg;r->peak_v=dp.peak_v;
                r->elapsed_ms=dp.elapsed_ms;r->request_id=dp.request_id;
                r->da_dir=FPGA_IO_DirectionAxis((uint8_t)a,0u);
                r->meas_dir=FPGA_IO_DirectionAxis((uint8_t)a,1u);
                r->ins_dir=0u;
                const uint8_t att=roll_holds[a].attitude;
                const float ins_ang=roll_input.angle[att];
                if(dir_probe_start_ins_valid[a]&&roll_input.have_frame&&
                   now-roll_input.tick<ROLL_TIMEOUT_MS&&isfinite(ins_ang)){
                    const float d_ins=ins_ang-dir_probe_start_ins[a];
                    if(d_ins>=0.15f)r->ins_dir=1u;
                    else if(d_ins<=-0.15f)r->ins_dir=2u;
                    if(r->ins_dir!=0u){
                        roll_holds[a].saved_direction=r->ins_dir;
                        roll_status_mask|=(uint8_t)(1u<<a);
                    }
                }
                dir_probe_start_ins_valid[a]=0u;
                dir_probe_status_mask|=(uint8_t)(1u<<a);
            }
            if(vc[a].enabled&&((s->velocity_mode&&s->speed_stable_ms>=STEADY_TIME_MS)||(!s->velocity_mode&&pc[a].in_position)))feedback.status[a]|=64;
            if(!vc[a].enabled&&!moving&&isfinite(vc[a].vel_dps)){s->motion_mode=9;feedback.status[a]=(feedback.status[a]&0xf0u)|9u;}
        }
        if(!FPGA_IO_Ready()||FPGA_IO_Fault()||!enc->online||freeze_ms[a]>=100||(enc->status&((1u<<4)|(1u<<9)))||(controlled(a)&&vc[a].watchdog))feedback.status[a]|=128;
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
        if(FPGA_IO_ENC_SyncClosedLoop((uint8_t)a)&&!FPGA_IO_ENC_FeedbackValid(enc))feedback.status[a]|=128;
#endif
    }
    if(!legacy_debug)send_control_board_status(now,vc);
    if(!legacy_debug&&display_enabled)display_sample(now,vc);
    capture_sample(now,vc,pc);
    history_index=(uint16_t)((history_index+1u)%1000u);
    if(Uart_tx_busy(UART_DEBUG_PORT))return;
    if(zero_reply_read!=zero_reply_write){
        TT_EncodeZeroReply(zero_reply_frame,&zero_replies[zero_reply_read]);
        if(Uart_try_send(UART_DEBUG_PORT,zero_reply_frame,TT_ZERO_REPLY_SIZE))
            zero_reply_read=(uint8_t)((zero_reply_read+1u)%COMMAND_QUEUE_SIZE);
        return;
    }
    if(storage_reply_pending){TT_EncodeStorage(storage_frame,&storage_reply);Uart_send(UART_DEBUG_PORT,storage_frame,TT_STORAGE_SIZE);storage_reply_pending=0;return;}
    if(limit_reply_read!=limit_reply_write){
        TT_EncodeLimitReply(limit_reply_frame,&limit_replies[limit_reply_read]);
        if(Uart_try_send(UART_DEBUG_PORT,limit_reply_frame,TT_LIMIT_REPLY_SIZE))
            limit_reply_read=(uint8_t)((limit_reply_read+1u)%COMMAND_QUEUE_SIZE);
        return;
    }
    if(protection_reply_read!=protection_reply_write){
        TT_EncodeProtectionReply(protection_reply_frame,&protection_replies[protection_reply_read]);
        if(Uart_try_send(UART_DEBUG_PORT,protection_reply_frame,TT_PROTECTION_REPLY_SIZE))
            protection_reply_read=(uint8_t)((protection_reply_read+1u)%COMMAND_QUEUE_SIZE);
        return;
    }
    if(direction_reply_read!=direction_reply_write){
        TT_EncodeDirectionReply(direction_reply_frame,&direction_replies[direction_reply_read]);
        if(Uart_try_send(UART_DEBUG_PORT,direction_reply_frame,TT_DIRECTION_REPLY_SIZE))
            direction_reply_read=(uint8_t)((direction_reply_read+1u)%COMMAND_QUEUE_SIZE);
        return;
    }
    if(!legacy_debug&&roll_status_mask){
        const unsigned axis=(roll_status_mask&1u)?0u:2u;
        const RollHold *const hold=&roll_holds[axis];
        const float angle=roll_input.angle[hold->attitude];
        TT_RollHoldStatus status={
            .state=hold->state,.reason=hold->reason,.tick=now,
            .roll_deg=isfinite(angle)?angle:0.0f,
            .command_dps=hold->command,.nav_status=roll_input.status,
            .flags=(uint8_t)((roll_ready_ms[hold->attitude]>=ROLL_READY_MS?TT_ROLL_HOLD_READY:0u)|
                            (roll_input.seen?TT_ROLL_HOLD_HAS_SAMPLE:0u)|
                            (axis==0u?TT_ROLL_HOLD_AXIS_CH0:0u)|
                            (TT_ROLL_HOLD_SELECTABLE?(TT_ROLL_HOLD_SELECTABLE_AXIS|TT_ROLL_HOLD_DUAL_AXIS):0u)|
                            (hold->attitude==TT_ROLL_HOLD_PITCH?TT_ROLL_HOLD_MEASURE_PITCH:0u)|
                            (ROLL_HOLD_SUPPORTED?TT_ROLL_HOLD_RATE_CONFIG:0u)),
            .direction=hold->direction?hold->direction:hold->saved_direction,.rate_limit_tenths=hold->rate_limit_tenths,
            .kp_tenths=hold->kp_tenths,.protocol=roll_report_protocol
        };
#if ROLL_HOLD_TUNING_SUPPORTED
        if(roll_report_protocol>=5u){
            status.tuning=roll_hold_tuning_readback((uint8_t)axis);
            if(hold->tuning_rejected)status.flags|=TT_ROLL_HOLD_TUNING_REJECTED;
        }
#endif
        const uint8_t length=TT_EncodeRollHoldStatus(roll_status_frame,&status);
        if(Uart_try_send(UART_DEBUG_PORT,roll_status_frame,length))
            roll_status_mask&=(uint8_t)~(1u<<axis);
        return;
    }
    if(!legacy_debug&&display_tail!=display_head){
        memcpy(display_tx,display_queue[display_tail],TT_DISPLAY_SIZE);
        Uart_send(UART_DEBUG_PORT,display_tx,TT_DISPLAY_SIZE);display_tail=(uint8_t)((display_tail+1u)%8u);return;
    }
    if(now-last_feedback_tick>=10u){TT_EncodeFeedback(feedback_frame,&feedback);Uart_send(UART_DEBUG_PORT,feedback_frame,sizeof(feedback_frame));last_feedback_tick+=10u;if(now-last_feedback_tick>100)last_feedback_tick=now;return;}
    if(capture.download_pending){
        if(!capture_outputs_disabled()){capture.download_pending=0;reject_axis(capture.axis,11u);parameter_pending|=(uint8_t)(1u<<capture.axis);return;}
        TT_CaptureSample records[TT_CAPTURE_CHUNK_RECORDS];uint8_t n;unsigned length;
        uint16_t index=capture.pending_index,oldest=(uint16_t)((capture.head+TT_CAPTURE_CAPACITY-capture.count)%TT_CAPTURE_CAPACITY);
        uint32_t oldest_serial=capture.serial-capture.count;uint16_t trigger=0xffffu;
        if(capture.trigger_serial!=0xffffffffu&&capture.trigger_serial>=oldest_serial&&capture.trigger_serial<capture.serial)trigger=(uint16_t)(capture.trigger_serial-oldest_serial);
        n=(uint8_t)(((unsigned)capture.count-index)>TT_CAPTURE_CHUNK_RECORDS?TT_CAPTURE_CHUNK_RECORDS:((unsigned)capture.count-index));
        for(a=0;a<n;++a)records[a]=capture_records[(oldest+index+a)%TT_CAPTURE_CAPACITY];
        length=TT_EncodeCapture(capture_frame,&capture.params,capture.id,index,capture.count,trigger,records,n,
                                capture.mode==TT_CAPTURE_INS?TT_CAPTURE_INS_SUBTYPE:TT_CAPTURE_AXIS_SUBTYPE);
        if(length)Uart_send(UART_DEBUG_PORT,capture_frame,(uint16_t)length);capture.download_pending=0;return;
    }
    if(!legacy_debug){
        const uint8_t next=protection_status_next,other=2u-next;
        const uint8_t due=(uint8_t)(protection_status_pending|
            (now-protection_status_tick[0]>=PROTECTION_STATUS_MS?1u:0u)|
            (now-protection_status_tick[2]>=PROTECTION_STATUS_MS?4u:0u));
        if(due){
            const uint8_t axis=due&(1u<<next)?next:other;
            TT_ProtectionReply reply;
            fill_protection_reply(&reply,axis+1u,0u,TT_PROTECTION_OK);
            TT_EncodeProtectionReply(protection_reply_frame,&reply);
            if(Uart_try_send(UART_DEBUG_PORT,protection_reply_frame,TT_PROTECTION_REPLY_SIZE)){
                protection_status_pending&=(uint8_t)~(1u<<axis);
                protection_status_tick[axis]=now;
                protection_status_next=2u-axis;
            }
            return;
        }
    }
    if(!legacy_debug){
        const uint8_t next=limit_status_next,other=2u-next;
        const uint8_t due=(uint8_t)(limit_status_pending|
            (now-limit_status_tick[0]>=ANGLE_LIMIT_STATUS_MS?1u:0u)|
            (now-limit_status_tick[2]>=ANGLE_LIMIT_STATUS_MS?4u:0u));
        if(due){
            const uint8_t axis=due&(1u<<next)?next:other;
            TT_LimitReply reply;
            fill_limit_reply(&reply,axis+1u,0u,TT_LIMIT_OK);
            TT_EncodeLimitReply(limit_reply_frame,&reply);
            if(Uart_try_send(UART_DEBUG_PORT,limit_reply_frame,TT_LIMIT_REPLY_SIZE)){
                limit_status_pending&=(uint8_t)~(1u<<axis);
                limit_status_tick[axis]=now;
                limit_status_next=2u-axis;
            }
            return;
        }
    }
    if(parameter_pending||now-last_parameter_tick>=500u){
        TT_Parameters p;uint8_t axis=next_parameter_axis;
        if(parameter_pending&1u)axis=0;else if(parameter_pending&4u)axis=2;
        fill_parameters(axis,&p);TT_EncodeParameters(parameter_frame,&p);Uart_send(UART_DEBUG_PORT,parameter_frame,TT_PARAM_SIZE);
        parameter_pending&=(uint8_t)~(1u<<axis);next_parameter_axis=axis==0?2u:0u;last_parameter_tick=now;return;
    }
    if(!legacy_debug&&digital_status_pending&&now-last_digital_status_tick>=DIGITAL_STATUS_MIN_INTERVAL_MS){
        FPGA_IO_DigitalSnapshot_t snapshot;
        FPGA_IO_GetDigitalSnapshot(&snapshot);
        const TT_DigitalStatus status={
            .din_filtered=snapshot.din_filtered,.din_active=snapshot.din_active,
            .dout_applied=snapshot.dout_applied,.valid=snapshot.valid,.tick=now
        };
        TT_EncodeDigitalStatus(digital_status_frame,&status);
        if(Uart_try_send(UART_DEBUG_PORT,digital_status_frame,TT_DIGITAL_STATUS_SIZE)){
            digital_status_pending=0u;
            last_digital_status_tick=now;
        }
        return;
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
        if(axis==2){TT_EncodeDebug(debug_frame,&d);Uart_send(UART_DEBUG_PORT,debug_frame,TT_DEBUG_SIZE);}
        else{TT_EncodeDebugAxis(debug_frame,&d,axis);Uart_send(UART_DEBUG_PORT,debug_frame,TT_DEBUG_AXIS_SIZE);}
        next_debug_axis=axis==0?2u:0u;last_debug_tick=now;
        return;
    }
    if(!legacy_debug){
        send_overshoot_report(now);
        if(filter_reply_read!=filter_reply_write&&!Uart_tx_busy(UART_DEBUG_PORT)){
            TT_EncodeFilterReply(filter_reply_frame,&filter_replies[filter_reply_read]);
            if(Uart_try_send(UART_DEBUG_PORT,filter_reply_frame,TT_FILTER_REPLY_SIZE)){
                filter_reply_read=(uint8_t)((filter_reply_read+1u)%COMMAND_QUEUE_SIZE);
                return;
            }
        }
        if(dir_probe_status_mask&&!Uart_tx_busy(UART_DEBUG_PORT)){
            const unsigned axis=(dir_probe_status_mask&1u)?0u:2u;
            TT_EncodeDirProbeStatus(dir_probe_status_frame,&dir_probe_reply[axis]);
            if(Uart_try_send(UART_DEBUG_PORT,dir_probe_status_frame,TT_DIR_PROBE_STATUS_SIZE)){
                dir_probe_status_mask&=(uint8_t)~(1u<<axis);
                return;
            }
        }
        if(stab_pid_status_mask&&!Uart_tx_busy(UART_DEBUG_PORT)){
            const unsigned axis=(stab_pid_status_mask&1u)?0u:2u;
            TT_StabPidStatus s={.axis=(uint8_t)axis,.cage_limit_deg=(uint8_t)(roll_hold_cage_limit_deg(axis)+0.5f),
                .cage_recover_s=(uint16_t)(roll_hold_cage_recover_ms(axis)/1000u),.revision=axis_state[axis].revision};
            uint8_t custom_flag=0u;
            VelCtrl_GetStabilizationPidAxis((uint8_t)axis,&s.kp,&s.ki,&s.kd,&custom_flag);
            s.custom=(uint8_t)((custom_flag?TT_STAB_PID_FLAG_CUSTOM:0u)|
                (roll_auto_start_enabled?TT_STAB_PID_FLAG_AUTO_START:0u)|
                ((roll_auto_start_enabled&&!roll_auto_suppressed[axis]&&!roll_hold_owns_axis(axis))?TT_STAB_PID_FLAG_AUTO_WAITING:0u)|
                (roll_axis_locked((uint8_t)axis)?TT_STAB_PID_FLAG_AXIS_LOCKED:0u)|
                ((roll_auto_start_enabled&&roll_auto_suppressed[axis])?TT_STAB_PID_FLAG_AUTO_SUPPRESSED:0u)|
                (telemetry_1k_enabled?TT_STAB_PID_FLAG_TELEMETRY_1K:0u));
            TT_EncodeStabPidStatus(stab_pid_status_frame,&s);
            if(Uart_try_send(UART_DEBUG_PORT,stab_pid_status_frame,TT_STAB_PID_STATUS_SIZE)){
                stab_pid_status_mask&=(uint8_t)~(1u<<axis);
                return;
            }
        }
        if(roll_report_protocol>=7u&&now-last_platform_100hz_tick>=PLATFORM_100HZ_PERIOD_MS&&
           !Uart_tx_busy(UART_DEBUG_PORT)){
            TT_Telemetry1k t;
            fill_telemetry_snapshot(now,vc,platform_100hz_counter,&t);
            TT_EncodePlatform100Hz(platform_100hz_frame,&t);
            if(Uart_try_send(UART_DEBUG_PORT,platform_100hz_frame,TT_PLATFORM_100HZ_SIZE)){
                ++platform_100hz_counter;
                last_platform_100hz_tick+=PLATFORM_100HZ_PERIOD_MS;
                if(now-last_platform_100hz_tick>100u)last_platform_100hz_tick=now;
                return;
            }
        }
        if(roll_report_protocol>=4u&&now-last_ins_attitude_tick>=INS_ATTITUDE_PERIOD_MS&&
           !Uart_tx_busy(UART_DEBUG_PORT)){
            const float roll=roll_input.angle[TT_ROLL_HOLD_ROLL];
            const float pitch=roll_input.angle[TT_ROLL_HOLD_PITCH];
            const uint8_t valid=(uint8_t)(roll_input.have_frame&&now-roll_input.tick<ROLL_TIMEOUT_MS&&
                isfinite(roll)&&isfinite(pitch));
            const TT_InsAttitudeStatus status={
                .tick=valid?roll_input.tick:now,
                .roll_deg=valid?roll:0.0f,.pitch_deg=valid?pitch:0.0f,
                .sequence=roll_input.sequence,.nav_status=roll_input.status,.valid=valid,
                .protocol=(uint8_t)(roll_report_protocol>=7u?2u:1u),
                .rx_frames=roll_input.rx_frames,
                .checksum_errors=roll_input.checksum_errors,
                .sequence_gaps=roll_input.sequence_gaps,
                .duplicates=roll_input.duplicates
            };
            const uint8_t length=TT_EncodeInsAttitudeStatus(ins_attitude_frame,&status);
            if(Uart_try_send(UART_DEBUG_PORT,ins_attitude_frame,length))
                last_ins_attitude_tick=now;
        }
    }
}
void Binary_AfterControlAxes(void){after_control(0);}
void Binary_AfterControl(uint8_t mode){axis_state[2].velocity_mode=mode;after_control(1);}
