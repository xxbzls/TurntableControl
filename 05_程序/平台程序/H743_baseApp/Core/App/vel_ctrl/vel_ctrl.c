/*=============================================================================
 * 速度闭环模块实现（纯PID）
 *
 * 调用约定：VelCtrl_1msIsrAxis(axis) 仅由 TIM1 1ms 中断在
 * FPGA_IO_1msIsrService() 之后调用；按轴直写 DAC0/DAC2 影子，
 * 下一个 FPGA 刷新边界生效。无 Axis 后缀的旧接口固定操作 CH2。
 * 主循环接口（SetTarget/SetPid/Enable）与中断并发：被写变量均为对齐的
 * float/uint8 单写，Cortex-M7 天然原子；SetPid 三个参数非同时生效
 * （CH2沿用旧实现）；CH0新PID核心通过临界区一起提交三项参数。
 *============================================================================*/
#include "vel_ctrl.h"
#include "pid_core.h"
#include "vel_integral.h"
#include "vel_integral_feedback.h"
#include "vel_pll.h"
#include "vel_ch0_angle_ff.h"
#include "../pos_ctrl/pos_ctrl.h"
#include "gpio.h"
#include "../fpga_io/fpga_io.h"
#include <math.h>
#include <string.h>

#define VEL_CTRL_MAX_SAMPLE_SPAN 20u
#define VEL_CTRL_CH2_I_DISPLACEMENT_ACTIVE \
    (VEL_CTRL_CH2_I_DISPLACEMENT_ENABLE && POS_CTRL_CH2_SCURVE_CASCADE_ENABLE)

/* Every control and measurement state belongs to one physical axis.
 * No shared current-axis selector: main-loop calls cannot redirect an ISR. */
typedef struct {
    float kp, ki, kd;
    float stab_kp, stab_ki, stab_kd;
    uint8_t stab_pid_custom;
    float target_set, target_ramp;
    float target_acceleration,jerk;
    double ramp_velocity,ramp_acceleration;
    uint8_t shape;
    uint8_t shaped_target; /* Rate command has already been limited by the caller. */
    float inertial_rate;   /* Gyro rate in the command frame, written with a shaped target. */
    float inertial_weight; /* 0 = encoder feedback, 1 = gyro feedback. */
    uint16_t inertial_sample_span; /* 0 = held INS frame; >=1 = ms since previous fresh INS frame. */
    uint8_t inertial_active;
    uint8_t fast_target; /* Diagnostic marker only; no control-state change. */
    uint8_t terminal_brake_command;
    VelCtrl_Diagnostics_t diag;
    float i, err_last, out_v;
#if VEL_CTRL_CH0_D_FILTER_MS > 0u || VEL_CTRL_CH2_D_FILTER_MS > 0u
    float filtered_error_rate;
    uint8_t derivative_ready;
#endif
    TT_PIDMemory pid_memory;
    uint8_t enabled, en_pending, watchdog, reverse_fault;
    uint16_t reverse_runaway_ms;
    float reverse_start_speed;
    VelCtrl_DirProbe_t probe;
    uint32_t probe_start_pos;
    float i_limit;
    uint8_t output_hold;
    uint8_t integrator_hold; /* Keep learned load bias; P/D and DAC remain active. */
    uint8_t terminal_release_request;
    float integral_deadband; /* Terminal I-setpoint width, deg/s. */
    TT_IntegralFeedback integral_feedback;
    float integral_feedback_ki;
    int8_t bias_recovery_direction;
    uint16_t last_seq;
    uint32_t last_pos;
    uint8_t vel_first, feedback_reversed;
    float vel_filt;
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
    float stabilization_pd_velocity;
    uint8_t stabilization_pd_active;
#endif
#if VEL_CTRL_CH0_PLL_ENABLE
    TT_VelPll pll;
#endif
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
    float vel_iir; /* Baseline feedback retained for the legacy I path. */
#endif
#if VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
    float previous_sample_velocity;
    uint8_t previous_sample_valid;
#endif
    /* At most VEL_CTRL_CH0_AVERAGE_MS segments cover the selected window.
     * Counts stay in double precision until conversion to degrees/second. */
    double average_counts[VEL_CTRL_CH0_AVERAGE_MS], average_sum;
    uint16_t average_ms[VEL_CTRL_CH0_AVERAGE_MS], average_elapsed;
    uint8_t average_head, average_count;
    uint16_t wd_seq_now, freeze_ms;
    uint16_t sample_age_ms; /* Control ticks since the last accepted sample. */
    uint8_t bad_frame_ms;   /* Consecutive ticks with invalid synchronized feedback. */
    uint8_t wd_has_seq, feedback_held;
} VelCtrl_State_t;

#define VEL_CTRL_STATE_INITIALIZER { \
    .kp = VEL_CTRL_DEF_KP, .ki = VEL_CTRL_DEF_KI, .kd = VEL_CTRL_DEF_KD, \
    .target_acceleration = VEL_CTRL_DEF_ACC_DPS2, \
    .i_limit = VEL_CTRL_I_LIMIT_DEF, .vel_first = 1u \
}
static VelCtrl_State_t s_axes[2] = {
    VEL_CTRL_STATE_INITIALIZER, VEL_CTRL_STATE_INITIALIZER
};

static VelCtrl_State_t *vel_state(uint8_t axis)
{
    if (axis == 0u) return &s_axes[0];
    if (axis == 2u) return &s_axes[1];
    return 0;
}

static inline int vel_cascaded_axis(uint8_t axis)
{
    return axis == 0u || (axis == 2u && POS_CTRL_CH2_SCURVE_CASCADE_ENABLE);
}

/* The estimator stays in the commissioned frame; this sign change works both ways. */
static inline float vel_orient(const VelCtrl_State_t *s, float value)
{
    return s->feedback_reversed ? -value : value;
}

static inline int vel_legacy_terminal_axis(uint8_t axis)
{
    return axis == 0u ? !VEL_CTRL_CH0_PID_CORE : vel_cascaded_axis(axis);
}

/* Project pin names: CH0 -> inner/PC12; CH2 -> outer/PC10. */
static void vel_write_enable(uint8_t axis, uint8_t enable)
{
    if (axis == 0u) {
        HAL_GPIO_WritePin(F_INNER_ENABLE_OUT_GPIO_Port, F_INNER_ENABLE_OUT_Pin,
                          enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
    } else if (axis == 2u) {
        HAL_GPIO_WritePin(F_OUTER_ENABLE_OUT_GPIO_Port, F_OUTER_ENABLE_OUT_Pin,
                          enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/* 电压(V)→DAC码：运放输出-10~+10V线性映射芯片0~2.5V（0x0000~0xFFFF）。 */
static uint16_t vel_volt_to_code(float v)
{
    int c;
    if (!isfinite(v) || v == 0.0f) return 0x8000u;
    if (v > VEL_CTRL_OUT_V_LIMIT)  v = VEL_CTRL_OUT_V_LIMIT;
    if (v < -VEL_CTRL_OUT_V_LIMIT) v = -VEL_CTRL_OUT_V_LIMIT;
    c = (int)((v + VEL_CTRL_OUT_V_LIMIT) * (65535.0f / (2.0f * VEL_CTRL_OUT_V_LIMIT)));
    if (c < 0) c = 0;
    if (c > 65535) c = 65535;
    return (uint16_t)c;
}

static void vel_reset_derivative(VelCtrl_State_t *s)
{
    s->err_last = 0.0f;
#if VEL_CTRL_CH0_D_FILTER_MS > 0u || VEL_CTRL_CH2_D_FILTER_MS > 0u
    s->filtered_error_rate = 0.0f;
    s->derivative_ready = 0u;
#endif
}

/* 停机：对应轴使能拉低并清控制状态；DAC归零沿用后续ISR输出路径。 */
static void vel_stop_internal(uint8_t axis, VelCtrl_State_t *s)
{
    s->enabled = 0u;
    s->en_pending = 0u;
    s->i = 0.0f;
    TT_IntegralFeedbackReset(&s->integral_feedback);
    s->integrator_hold = 0u;
    s->integral_deadband = 0.0f;
    s->terminal_release_request = 0u;
    s->bias_recovery_direction = 0;
    vel_reset_derivative(s);
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
    s->stabilization_pd_active = 0u;
#endif
    TT_PIDReset(&s->pid_memory);
    s->target_ramp = 0.0f;
    s->shaped_target = 0u;
    s->inertial_weight = 0.0f;
    s->inertial_sample_span = 1u;
    s->inertial_active = 0u;
    s->fast_target = 0u;
    s->ramp_velocity = s->ramp_acceleration = 0.0;
    s->terminal_brake_command = 0u;
    s->feedback_held = 0u;
    s->reverse_runaway_ms = 0u;
    s->reverse_start_speed = 0.0f;
    if (s->probe.state == VEL_DIR_PROBE_RUNNING) {
        s->probe.state = VEL_DIR_PROBE_ABORTED;
        s->probe.completed_flag = 1u;
    }
    memset(&s->diag,0,sizeof(s->diag));
    s->out_v = 0.0f;
    vel_write_enable(axis, 0u);
}

void VelCtrl_StopFaultAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    vel_stop_internal(axis, s);
    s->target_set = 0.0f;
    s->watchdog = 1u;
    FPGA_IO_DAC_WriteIsr(axis, 0x8000u);
}

void VelCtrl_RebaseFeedbackAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0 || s->enabled || s->en_pending) return;

    const float raw_velocity = s->diag.raw_velocity;
    vel_stop_internal(axis, s);
    s->reverse_fault = 0u;
    s->target_set = 0.0f;
    s->output_hold = 0u;
    s->feedback_reversed = FPGA_IO_ENC_Data(axis)->direction_reversed;
    s->diag.raw_velocity = raw_velocity;
}

#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
/* Called from the control ISR. Never difference across invalid feedback. */
static void vel_stop_feedback(uint8_t axis, VelCtrl_State_t *s, int fpga_ready)
{
    if (s->enabled || s->en_pending) {
        vel_stop_internal(axis, s);
        s->target_set = 0.0f;
        s->watchdog = 1u;
    }
    s->vel_first = 1u;
    s->vel_filt = s->diag.raw_velocity = 0.0f;
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
    s->stabilization_pd_velocity = 0.0f;
#endif
    s->diag.sample_delta = 0u;
    if (axis == 0u) {
        /* 滑动平均窗口不能把故障前的位移带到恢复后的测速里。 */
        s->average_head = s->average_count = 0u;
        s->average_elapsed = 0u;
        s->average_sum = 0.0;
    }
    if (fpga_ready) FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
}
#endif

void VelCtrl_InitAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    vel_stop_internal(axis, s);
    s->watchdog = 0u;
    s->vel_first = 1u;
    s->feedback_reversed = 0u;
    s->vel_filt = 0.0f;
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
    s->stabilization_pd_velocity = 0.0f;
#endif
    s->average_head = s->average_count = 0u;
    s->average_elapsed = 0u;
    s->average_sum = 0.0;
    s->freeze_ms = 0u;
    s->wd_seq_now = 0u;
    s->sample_age_ms = 0u;
    s->bad_frame_ms = 0u;
    s->wd_has_seq = 0u;
    s->target_set = 0.0f;
    s->target_acceleration = VEL_CTRL_DEF_ACC_DPS2;
    s->jerk = VEL_CTRL_DEF_JERK_DPS3;
    s->shape = vel_cascaded_axis(axis) ? 1u : 0u;
    s->kp = VEL_CTRL_DEF_KP;
    s->ki = VEL_CTRL_DEF_KI;
    s->kd = VEL_CTRL_DEF_KD;
    s->i_limit = VEL_CTRL_I_LIMIT_DEF;
    s->output_hold = 0u;
    /* 上电确保对应轴DAC输出0V（请求语义，≤2ms生效） */
    FPGA_IO_DAC_Set(axis, vel_volt_to_code(0.0f));
}

/* A finite, time-weighted window; the control interval remains 1ms.
 * For regular 1ms samples this averages VEL_CTRL_CH0_AVERAGE_MS raw velocities.
 * A skipped sample contributes its measured displacement and sequence duration.
 * If the window boundary crosses that interval, assume uniform motion within
 * that interval only; no missing intermediate encoder values are known. */
static float vel_average_window(VelCtrl_State_t *s, int32_t counts, uint16_t ms)
{
    uint8_t slot;
    if (s->average_count == VEL_CTRL_CH0_AVERAGE_MS) {
        slot = s->average_head;
        s->average_sum -= s->average_counts[slot];
        s->average_elapsed -= s->average_ms[slot];
        s->average_head = (uint8_t)((slot + 1u) % VEL_CTRL_CH0_AVERAGE_MS);
        s->average_count--;
    }
    slot = (uint8_t)((s->average_head + s->average_count) % VEL_CTRL_CH0_AVERAGE_MS);
    s->average_counts[slot] = (double)counts;
    s->average_ms[slot] = ms;
    s->average_sum += (double)counts;
    s->average_elapsed += ms;
    s->average_count++;
    while (s->average_elapsed > VEL_CTRL_CH0_AVERAGE_MS) {
        const uint16_t excess = (uint16_t)(s->average_elapsed - VEL_CTRL_CH0_AVERAGE_MS);
        slot = s->average_head;
        if (s->average_ms[slot] <= excess) {
            s->average_sum -= s->average_counts[slot];
            s->average_elapsed -= s->average_ms[slot];
            s->average_head = (uint8_t)((slot + 1u) % VEL_CTRL_CH0_AVERAGE_MS);
            s->average_count--;
        } else {
            const double removed = s->average_counts[slot] * (double)excess / (double)s->average_ms[slot];
            s->average_counts[slot] -= removed;
            s->average_ms[slot] -= excess;
            s->average_sum -= removed;
            s->average_elapsed -= excess;
        }
    }
    /* Startup uses the actual elapsed span; do not zero-pad the history. */
    return (float)(s->average_sum * (360000.0 / (double)VEL_CTRL_ENC_MODULO) /
                   (double)s->average_elapsed);
}

static inline float vel_feedback_alpha(uint8_t axis)
{
    return axis == 0u ? VEL_CTRL_CH0_LPF_ALPHA : VEL_CTRL_CH2_LPF_ALPHA;
}

/* 两轴25位模差分处理过零，沿用 sample_seq 每计数1ms的时间基准。
 * CH0按工程配置选择测速，CH2保留原IIR；无新样本时保持上次速度。 */
static uint16_t vel_sample_span(uint8_t axis, const VelCtrl_State_t *s,
                                const FPGA_IO_Enc_t *e, uint16_t sample_age_ms)
{
    uint16_t dseq = (uint16_t)(e->sample_seq - s->last_seq);
    /* 错误帧可能不推进FPGA序号，按两个时基中较长的间隔校验和测速。 */
    if (FPGA_IO_ENC_SyncClosedLoop(axis) && dseq != 0u && sample_age_ms > dseq)
        dseq = sample_age_ms;
    return dseq;
}

static int vel_has_new_sample(const VelCtrl_State_t *s, const FPGA_IO_Enc_t *e)
{
    return !s->wd_has_seq || e->sample_seq != s->wd_seq_now;
}

uint8_t VelCtrl_FeedbackFreshAxis(uint8_t axis)
{
    const VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return 0u;
    if (!FPGA_IO_ENC_SyncClosedLoop(axis)) return 1u;

    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);
    const uint16_t age = s->sample_age_ms == UINT16_MAX ? UINT16_MAX :
                         (uint16_t)(s->sample_age_ms + 1u);
    return FPGA_IO_ENC_FeedbackValid(e) && vel_has_new_sample(s, e) &&
           (s->vel_first || vel_sample_span(axis, s, e, age) <= VEL_CTRL_MAX_SAMPLE_SPAN);
}

uint8_t VelCtrl_FeedbackHeldAxis(uint8_t axis)
{
    const VelCtrl_State_t * const s = vel_state(axis);
    return s != 0 && s->feedback_held;
}

uint16_t VelCtrl_FeedbackSpanMsAxis(uint8_t axis)
{
    const VelCtrl_State_t * const s = vel_state(axis);
    return s != 0 ? s->diag.sample_delta : 0u;
}

static void vel_measure(uint8_t axis, VelCtrl_State_t *s, const FPGA_IO_Enc_t *e,
                        uint16_t dseq)
{
    s->diag.sample_delta=dseq<=VEL_CTRL_MAX_SAMPLE_SPAN?dseq:0u; /* Ignore rejected gaps. */

    if (s->vel_first != 0u) {
        s->vel_first = 0u;
        s->sample_age_ms = 0u;
        s->diag.sample_delta=0;
        s->last_seq = e->sample_seq;
        s->last_pos = FPGA_IO_ENC_BasePosition(e);
        s->vel_filt = 0.0f;
#if VEL_CTRL_CH0_PLL_ENABLE
        TT_VelPllReset(&s->pll);
#endif
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        s->vel_iir = 0.0f;
#endif
#if VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        s->previous_sample_valid = 0u;
#endif
        s->diag.raw_velocity = 0.0f;
        return;
    }
    if (dseq == 0u) {
        return;                                 /* 无新样本：速度保持 */
    }
    /* 保留工程标定坐标，运行期置零不改变两笔样本间的实际位移。 */
    const uint32_t position = FPGA_IO_ENC_BasePosition(e);
    if (dseq <= VEL_CTRL_MAX_SAMPLE_SPAN) {
        const float alpha = vel_feedback_alpha(axis);
        uint32_t umod = (position - s->last_pos) & (VEL_CTRL_ENC_MODULO - 1u);
        int32_t  d = (int32_t)umod;
        float    v;

        if (d >= (int32_t)(VEL_CTRL_ENC_MODULO >> 1)) {
            d -= (int32_t)VEL_CTRL_ENC_MODULO;
        }
        v = (float)d * (360.0f / (float)VEL_CTRL_ENC_MODULO) * (1000.0f / (float)dseq);
        s->diag.raw_velocity=v;
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        if (axis == 0u) {
            s->vel_iir += alpha * (v - s->vel_iir);
#if VEL_CTRL_CH0_PLL_ENABLE
            s->vel_filt = TT_VelPllStep(&s->pll, d, dseq) * (360.0f / VEL_CTRL_ENC_MODULO);
#else
            /* A span of two or more encoder periods already provides a
             * displacement average. With one new period, blend in the last
             * period (estimated by its segment mean if that segment skipped).
             * Repeated reads never insert an extra zero into the history. */
            float feedback = v;
            if (dseq == 1u && s->previous_sample_valid)
                feedback = 0.5f * (v + s->previous_sample_velocity);
            s->previous_sample_velocity = v;
            s->previous_sample_valid = 1u;
            s->vel_filt += alpha * (feedback - s->vel_filt);
#endif
        } else
#endif
        if (axis == 0u && VEL_CTRL_CH0_AVERAGE_ENABLE) s->vel_filt = vel_average_window(s, d, dseq);
        else s->vel_filt += alpha * (v - s->vel_filt);
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
        if (axis == 0u) s->stabilization_pd_velocity = vel_average_window(s, d, dseq);
#endif
    } else if (axis == 0u) {
        /* A rejected gap must not carry old motion into a rebuilt window. */
        s->average_head = s->average_count = 0u;
        s->average_elapsed = 0u;
        s->average_sum = 0.0;
        s->vel_filt = s->diag.raw_velocity = 0.0f;
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
        s->stabilization_pd_velocity = 0.0f;
#endif
#if VEL_CTRL_CH0_PLL_ENABLE
        TT_VelPllReset(&s->pll);
#endif
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        s->vel_iir = 0.0f;
#endif
#if VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        s->previous_sample_valid = 0u;
#endif
    }
    /* 无效时间基准：仅重建基准不出速度。 */
    s->last_seq = e->sample_seq;
    s->last_pos = position;
    s->sample_age_ms = 0u;
}

static double vel_command_acc_bound(double distance, double jerk)
{
    double da = jerk * 0.001;
    double n;
    if (distance <= 0.0) return 0.0;
    n = floor(sqrt(0.25 + 2.0 * distance / (da * 0.001)) - 0.5);
    return distance / ((n + 1.0) * 0.001) + 0.5 * n * da;
}

/* 反向先平滑停到0且收尽加速度，再向新方向加速。在线降低上限或
 * 请求突变时，旧加速度必须按jerk收回，允许物理上必要的暂时超限；
 * 固定上限的制动包络同时约束两侧，避免追踪请求变化造成额外超速。 */
static double vel_command_step(VelCtrl_State_t *s, double requested, float vmax, float acc,
                               float dec, float jerk)
{
    double delta, target_acc, limit, bound;
    double da = (double)jerk * 0.001;
    double next;

    if (s->ramp_velocity * requested < 0.0 ||
        (s->ramp_velocity == 0.0 && s->ramp_acceleration != 0.0)) {
        requested = 0.0;
    }
    delta = requested - s->ramp_velocity;
    /* 同向增速用PACC；减速及反向制动用PDEC。 */
    limit = (s->ramp_velocity * requested >= 0.0 &&
             fabs(requested) > fabs(s->ramp_velocity)) ? acc : dec;
    target_acc = vel_command_acc_bound(fabs(delta), jerk);
    if (target_acc > limit) target_acc = limit;
    if (delta < 0.0) target_acc = -target_acc;

    bound = vel_command_acc_bound((double)vmax - s->ramp_velocity, jerk);
    if (target_acc > bound) target_acc = bound;
    bound = -vel_command_acc_bound((double)vmax + s->ramp_velocity, jerk);
    if (target_acc < bound) target_acc = bound;

    if (target_acc > s->ramp_acceleration + da) target_acc = s->ramp_acceleration + da;
    if (target_acc < s->ramp_acceleration - da) target_acc = s->ramp_acceleration - da;
    next = s->ramp_velocity + target_acc * 0.001;
    /* 仅清除积分舍入；加速度仍由本拍实际速度增量计算，不提前清零。 */
    if (fabs(next - requested) < 1.0e-13 && fabs(target_acc) <= da &&
        fabs((requested - s->ramp_velocity) / 0.001 - s->ramp_acceleration) <= da * 1.000001) {
        next = requested;
        target_acc = (next - s->ramp_velocity) / 0.001;
    }
    s->ramp_acceleration = target_acc;
    return next;
}


void VelCtrl_1msIsrAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);
    s->feedback_reversed = e->direction_reversed;
    float u = 0.0f;
    if (s->sample_age_ms < 0xFFFFu) s->sample_age_ms++;
    s->feedback_held = 0u;
    s->diag.bias_recovery = 0u;
    s->diag.terminal_brake = 0u;
    s->diag.terminal_integral = 0u;
    s->diag.terminal_unwind = 0u;
    s->diag.terminal_release = 0u;
    s->diag.displacement_integral = 0u;
    s->diag.displacement_reconciled = 0u;

    if (FPGA_IO_Ready() == 0u) {
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
        if (FPGA_IO_ENC_SyncClosedLoop(axis)) {
            vel_stop_feedback(axis, s, 0);
            return;
        }
#endif
        vel_stop_internal(axis, s);
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        if (axis == 0u) s->vel_first = 1u;
#endif
        return;
    }

    /* FPGA运行期故障(GLOBAL_ERROR)：停机并锁存watchdog，测速继续供观测。 */
    if (FPGA_IO_Fault() != 0u && (s->enabled != 0u || s->en_pending != 0u)) {
        vel_stop_internal(axis, s);
        s->target_set = 0.0f;
        s->watchdog = 1u;
    }

    const int synchronized = FPGA_IO_ENC_SyncClosedLoop(axis);
    const int valid = !synchronized || FPGA_IO_ENC_FeedbackValid(e);
    const int fresh = valid && (synchronized ? vel_has_new_sample(s, e) :
                                           e->sample_seq != s->wd_seq_now);
    const uint16_t sample_span = fresh ? vel_sample_span(axis, s, e, s->sample_age_ms) : 0u;
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    if (!valid) {
        if (s->bad_frame_ms < 0xFFu) s->bad_frame_ms++;
        /* 只有运行中的轴容忍短时坏帧；未使能/使能等待中仍按单帧处理。 */
        if (s->enabled == 0u || s->bad_frame_ms >= VEL_CTRL_BAD_FRAME_LIMIT) {
            vel_stop_feedback(axis, s, 1);
            return;
        }
    } else {
        s->bad_frame_ms = 0u;
    }
#endif

    /* 看门狗：sample_seq冻结>VEL_CTRL_WD_FREEZE_MS → 自动停机（防飞车） */
    if (!fresh) {
        if (s->freeze_ms < 0xFFFFu) s->freeze_ms++;
    } else {
        s->wd_seq_now = e->sample_seq;
        s->wd_has_seq = 1u;
        s->freeze_ms = 0u;
    }
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    if (synchronized && (s->freeze_ms >= VEL_CTRL_WD_FREEZE_MS ||
        (s->vel_first && !fresh) || (fresh && !s->vel_first &&
         sample_span > VEL_CTRL_MAX_SAMPLE_SPAN))) {
        vel_stop_feedback(axis, s, 1);
        return;
    }
    if (synchronized && s->enabled && !fresh) {
        /* 保留上一次提交的DAC影子值，来源可能是速度环或位置直出。 */
        s->feedback_held = 1u;
        s->diag.sample_delta = 0u;
        return;
    }
#endif
    if (s->freeze_ms >= VEL_CTRL_WD_FREEZE_MS) {
        if (s->enabled != 0u || s->en_pending != 0u) {
            vel_stop_internal(axis, s);
            s->watchdog = 1u;
        }
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
        if (axis == 0u) s->vel_first = 1u;
#endif
    }

    /* 测速（使能与否都测，供STATUS与STREAM观测） */
    vel_measure(axis, s, e, sample_span);

    /* 使能时序：0V已写，等2拍（≥2个FPGA刷新边界）再置对应轴使能。 */
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    /* Wait for a new accepted sample before actually energizing the axis. */
    const int can_energize = !synchronized || s->en_pending > 1u || fresh;
#else
    const int can_energize = 1;
#endif
    if (s->en_pending != 0u && can_energize) {
        s->en_pending--;
        if (s->en_pending == 0u) {
            vel_write_enable(axis, 1u);
            s->enabled = 1u;
        }
    }

    if (s->output_hold != 0u && (!POS_CTRL_CH0_DIRECT_ENABLE || axis != 0u || s->enabled != 0u)) {
        /* 位置直出模式：内环输出路径整体屏蔽（不积分不写DAC）。
         * 对应轴DAC每拍仅由pos_ctrl一个写者——消除双写竞态（1ms刷新边界
         * 偶尔落在两写之间时，陈旧/饱和的内环输出会泄漏到真实输出） */
        s->target_ramp = 0.0f;
        s->shaped_target = 0u;
        s->fast_target = 0u;
        s->ramp_velocity=s->ramp_acceleration=0;
        s->diag.p_term=s->diag.i_candidate=s->diag.d_term=s->diag.unclamped=s->diag.command_acceleration=s->diag.command_used=0;
        s->i = 0.0f;
        vel_reset_derivative(s);
        TT_PIDReset(&s->pid_memory);
        s->out_v = 0.0f;
        TT_IntegralFeedbackReset(&s->integral_feedback);
        return;
    }

    if (s->enabled != 0u) {
        /* 速度模式目标斜坡：每ms变化量=设置的加速度(°/s²)×0.001s。 */
        const float previous_command=s->target_ramp;
        const uint8_t inertial_feedback=(uint8_t)(VEL_CTRL_STABILIZATION_GYRO_FEEDBACK&&
            s->shaped_target&&s->inertial_weight>0.0f);
        const float encoder_velocity=vel_orient(s,s->vel_filt);
        const float measured_velocity=inertial_feedback?encoder_velocity+
            s->inertial_weight*(s->inertial_rate-encoder_velocity):encoder_velocity;
        if(s->shaped_target){
            s->target_ramp=s->target_set;
            s->ramp_velocity=s->target_ramp;
            s->ramp_acceleration=0.;
        }else if(s->shape){
            s->ramp_velocity=vel_command_step(s,s->target_set,VEL_CTRL_TARGET_LIMIT,
                s->target_acceleration,s->target_acceleration,s->jerk);
            s->target_ramp=(float)s->ramp_velocity;
        }else if (s->target_ramp < s->target_set) {
            s->target_ramp += s->target_acceleration * 0.001f;
            if (s->target_ramp > s->target_set) s->target_ramp = s->target_set;
        } else if (s->target_ramp > s->target_set) {
            s->target_ramp -= s->target_acceleration * 0.001f;
            if (s->target_ramp < s->target_set) s->target_ramp = s->target_set;
        }

        if(!s->shape){s->ramp_velocity=s->target_ramp;s->ramp_acceleration=0;}
        /* Position has already written target_ramp for this PID cycle.
         * Preserve the prior consumed command only for aligned diagnostics.
         * The rate ramp and all PID/output calculations remain unchanged. */
        s->diag.command_acceleration=(s->fast_target||s->shaped_target)?
            (s->target_ramp-s->diag.command_used)*1000.f:
            s->shape?(float)s->ramp_acceleration:(s->target_ramp-previous_command)*1000.f;
        s->diag.command_used=s->target_ramp;
        s->diag.terminal_brake=(s->fast_target && s->terminal_brake_command)?1u:0u;
        if(axis==0u && VEL_CTRL_CH0_PID_CORE){
            TT_PIDResult result;
            if (synchronized && sample_span > 1u && s->pid_memory.ready)
                s->pid_memory.feedback_last = measured_velocity;
            if(TT_PIDStep(&s->pid_memory,&s->i,&s->err_last,s->kp,s->ki,s->kd,
                .001f,s->target_ramp,measured_velocity,s->out_v,s->i_limit,
                VEL_CTRL_OUT_V_LIMIT,s->integrator_hold,s->bias_recovery_direction,
                VEL_CTRL_CH0_BIAS_RECOVERY_VPS,&result)!=0){
                VelCtrl_StopFaultAxis(axis);
                s->pid_memory.fault=1u;
                return;
            }else{
                s->diag.p_term=result.p;s->diag.i_candidate=result.i_candidate;
                s->diag.d_term=result.d;s->diag.unclamped=result.unclamped;
                s->diag.bias_recovery=result.recovered;u=result.output;
            }
        }else
        /* PID（1ms）：P+I(clamping抗饱和)+D */
        {
            const int terminal_command = s->fast_target && vel_cascaded_axis(axis);
            const uint16_t d_span_ms = inertial_feedback ? s->inertial_sample_span :
                                       (uint16_t)(synchronized && sample_span > 1u ? sample_span : 1u);
            const int update_derivative = (!inertial_feedback || d_span_ms > 0u);
            const float derivative_hz = d_span_ms > 1u ? 1000.0f / (float)d_span_ms : 1000.0f;
            float err = s->target_ramp - measured_velocity;
            if (s->inertial_active != inertial_feedback) {
                /* Changing the feedback source must not differentiate the step. */
                vel_reset_derivative(s);
                s->err_last = err;
                s->inertial_active = inertial_feedback;
            }
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
            /* The INS outer loop supplies shaped targets. Only its P and D
             * use the longer window; I still uses the original measurement. */
            if (axis == 0u) {
                if (s->shaped_target)
                    err = s->target_ramp - vel_orient(s,s->stabilization_pd_velocity);
                if (s->stabilization_pd_active != s->shaped_target) {
                    vel_reset_derivative(s);
                    s->err_last = err;
                    s->stabilization_pd_active = s->shaped_target;
                }
            }
#endif
            const float gyro_weight = inertial_feedback ? s->inertial_weight : 0.0f;
            const float target_kp = s->stab_pid_custom ? s->stab_kp : s->kp;
            const float target_ki = s->stab_pid_custom ? s->stab_ki : s->ki;
            const float target_kd = s->stab_pid_custom ? s->stab_kd : s->kd;
            const float kp_eff = s->kp + gyro_weight * (target_kp - s->kp);
            const float ki_eff = s->ki + gyro_weight * (target_ki - s->ki);
            const float kd_eff = s->kd + gyro_weight * (target_kd - s->kd);
            float p = kp_eff * err;
            float d = update_derivative ? kd_eff * (err - s->err_last) * derivative_hz : 0.0f;
#if VEL_CTRL_CH0_D_FILTER_MS > 0u || VEL_CTRL_CH2_D_FILTER_MS > 0u
            const uint32_t d_filter_ms = axis == 0u ? VEL_CTRL_CH0_D_FILTER_MS : VEL_CTRL_CH2_D_FILTER_MS;
            if (d_filter_ms > 0u && vel_cascaded_axis(axis)) {
                /* Backward-Euler low pass on the error derivative using the real feedback interval. */
                if (update_derivative) {
                    const float dt_ms = (float)(d_span_ms > 0u ? d_span_ms : 1u);
                    const float weight = dt_ms / (dt_ms + (float)d_filter_ms);
                    if (s->derivative_ready != 0u) {
                        const float error_rate = (err - s->err_last) * derivative_hz;
                        s->filtered_error_rate += weight * (error_rate - s->filtered_error_rate);
                    }
                    s->derivative_ready = 1u;
                }
                d = kd_eff * s->filtered_error_rate;
            }
#endif
            const float i_command = (terminal_command &&
                s->target_ramp * s->i > 0.0f) ?
                TT_IntegralCommand(s->target_ramp, s->integral_deadband) : s->target_ramp;
            /* Only a correction reinforcing existing I loses its small DC drive.
             * Keep -measured_velocity in I so residual motion can unwind travel
             * torque. Opposing position correction keeps its full I action.
             * This is NOT a dead zone on the encoder or total output. */
            float integral_velocity = measured_velocity;
#if VEL_CTRL_CH0_PLL_ENABLE || VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
            if (axis == 0u) integral_velocity = vel_orient(s,s->vel_iir);
#endif
            float i_new = s->integrator_hold ? s->i :
                s->i + ki_eff * (i_command - integral_velocity) * 0.001f;
            float sat;
            uint8_t reset_feedback=0u;
#if VEL_CTRL_CH0_I_DISPLACEMENT_ACTIVE || VEL_CTRL_CH2_I_DISPLACEMENT_ACTIVE
            /* Encoder displacement must not overwrite an integral closed on the gyro. */
            if (inertial_feedback) TT_IntegralFeedbackReset(&s->integral_feedback);
            else if (axis == 0u ? VEL_CTRL_CH0_I_DISPLACEMENT_ACTIVE : VEL_CTRL_CH2_I_DISPLACEMENT_ACTIVE) {
                /* Do not reconcile a prediction made under a different Ki.
                 * Observe online Ki changes here, with ISR-owned prediction state. */
                if(s->ki!=s->integral_feedback_ki) {
                    TT_IntegralFeedbackReset(&s->integral_feedback);
                    s->integral_feedback_ki=s->ki;
                }
                if(s->integrator_hold)TT_IntegralFeedbackReset(&s->integral_feedback);
                else {
                    /* 恢复后的测速使用实际跨越时间。本拍只积分一次，禁止补算
                     * 已暂停的控制拍，否则会在恢复瞬间集中注入陈旧位移。 */
                    if (synchronized && sample_span > 1u)
                        TT_IntegralFeedbackReset(&s->integral_feedback);
                    /* Use the SAME private snapshot already consumed by
                     * vel_measure(), not a second asynchronous encoder read. */
                    const double area=TT_IntegralFeedbackStep(&s->integral_feedback,
                        FPGA_IO_ENC_OrientCount(e,s->last_pos),s->last_seq,
                        integral_velocity,vel_feedback_alpha(axis));
                    s->diag.displacement_integral=1u;
                    s->diag.displacement_reconciled=s->integral_feedback.corrected;
                    if(s->integral_feedback.corrected) {
                        i_new=(float)((double)s->i+(double)s->ki*
                            ((double)i_command*0.001-area));
                    }
                }
            }
#endif
            const int band_release = terminal_command ?
                TT_IntegralBandReleaseDirection(s->target_ramp, s->i,
                    s->integral_deadband, s->terminal_release_request) : 0;
            const int recovery_direction = band_release ? band_release :
                terminal_command ?
                TT_IntegralRecoveryDirection(s->target_ramp, s->i,
                    s->integral_deadband, s->bias_recovery_direction) : s->bias_recovery_direction;

            s->diag.terminal_integral = (terminal_command &&
                                         s->integral_deadband > 0.0f) ? 1u : 0u;

            /* A stalled terminal correction can inherit the opposite travel
             * bias. Unwind that bias gradually, never add reinforcing bias,
             * never clear the supporting integral on arrival. The position
             * loop withdraws the stalled hint as encoder progress resumes.
             * The terminal deadband candidate may start the same bounded
             * unwind earlier, when a tiny command already opposes travel I.
             * The opt-in inner-band candidate also unloads aligned travel I.
             * Apply ONE rate only; never stack stalled/early/band recovery. */
            if (vel_cascaded_axis(axis) && !s->integrator_hold &&
                (float)recovery_direction * s->i < 0.0f) {
                const float recovery_vps = axis == 0u ? VEL_CTRL_CH0_BIAS_RECOVERY_VPS :
                                                       VEL_CTRL_CH2_BIAS_RECOVERY_VPS;
                i_new += (float)recovery_direction * recovery_vps * 0.001f;
                if (i_new * s->i < 0.0f) {i_new = 0.0f;reset_feedback=1u;}
                s->diag.bias_recovery = 1u;
                s->diag.terminal_release = band_release ? 1u : 0u;
                s->diag.terminal_unwind = (!band_release && s->bias_recovery_direction == 0) ? 1u : 0u;
            }

            if (update_derivative) s->err_last = err;
            if (!TT_PIDFloatInRange(p) || !TT_PIDFloatInRange(d) ||
                !TT_PIDFloatInRange(i_new)) {
                VelCtrl_StopFaultAxis(axis);
                return;
            }
            /* 条件积分限幅（位置终段收紧用）：限住积分储能在摩擦死区
             * 里的充放电，消除换向拖尾极限环 */
            if (i_new > s->i_limit)       {i_new = s->i_limit;reset_feedback=1u;}
            else if (i_new < -s->i_limit) {i_new = -s->i_limit;reset_feedback=1u;}

            u = p + i_new + d;
#if VEL_CTRL_CH0_ANGLE_FF_ENABLE
            if (axis == 0u && e->online && !(e->status & ((1u << 4) | (1u << 9)))) {
                const float angle = (float)s->last_pos * (360.0f / (float)VEL_CTRL_ENC_MODULO);
                u += vel_orient(s,TT_Ch0AngleFeedforward(angle,vel_orient(s,s->target_ramp),s->vel_filt));
            }
#endif
            s->diag.p_term=p;s->diag.i_candidate=i_new;s->diag.d_term=d;s->diag.unclamped=u;
            if (!TT_PIDFloatInRange(u)) {
                VelCtrl_StopFaultAxis(axis);
                return;
            }
            sat = u;
            if (sat > VEL_CTRL_OUT_V_LIMIT) {
                sat = VEL_CTRL_OUT_V_LIMIT;
                if (i_new > s->i) {i_new = s->i;reset_feedback=1u;} /* 输出饱和且误差同号→冻结积分 */
            } else if (sat < -VEL_CTRL_OUT_V_LIMIT) {
                sat = -VEL_CTRL_OUT_V_LIMIT;
                if (i_new < s->i) {i_new = s->i;reset_feedback=1u;}
            }
            s->i = i_new;
            if(reset_feedback)TT_IntegralFeedbackReset(&s->integral_feedback);
            u = sat;
            /* 普通编码器闭环正反馈飞车急停保护：
             * 仅针对普通编码器闭环（!inertial_feedback），|u|>=0.40V 且 |v|>=0.50°/s
             * 持续 80ms 反向不减速→急停（稳台陀螺环需抵抗外力/载体扰动，不启用此项，
             * 符号安全由安全低电压方向自检与角度限位保护）。 */
            if (!inertial_feedback &&
                fabsf(u) >= VEL_CTRL_REVERSE_MIN_V &&
                (u * measured_velocity) < 0.0f &&
                fabsf(measured_velocity) >= VEL_CTRL_REVERSE_MIN_DPS) {
                const float abs_v = fabsf(measured_velocity);
                if (s->reverse_runaway_ms == 0u) {
                    s->reverse_start_speed = abs_v;
                    s->reverse_runaway_ms = 1u;
                } else if (abs_v >= s->reverse_start_speed - 0.05f) {
                    if (s->reverse_runaway_ms < 0xFFFFu) s->reverse_runaway_ms++;
                    if (s->reverse_runaway_ms >= VEL_CTRL_REVERSE_TRIP_MS) {
                        vel_stop_internal(axis, s);
                        s->target_set = 0.0f;
                        s->reverse_fault = 1u;
                        FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                        return;
                    }
                } else {
                    s->reverse_runaway_ms = 0u;
                }
            } else {
                s->reverse_runaway_ms = 0u;
            }
        }
    } else {
        /* 安全低电压开环方向自检（未闭环时运行，位移达 0.35° 或满 350ms 立即归零退使能） */
        if (s->probe.state == VEL_DIR_PROBE_RUNNING && s->en_pending == 0u) {
            if (e->online == 0u || (e->status & ((1u << 4) | (1u << 9)))) {
                s->probe.state = VEL_DIR_PROBE_ABORTED;
                s->probe.completed_flag = 1u;
                s->out_v = 0.0f;
                vel_write_enable(axis, 0u);
                FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                return;
            }
            if (s->probe.elapsed_ms < VEL_CTRL_EN_PENDING_MS) {
                if (s->probe.elapsed_ms == (uint16_t)(VEL_CTRL_EN_PENDING_MS - 1u)) {
                    s->probe_start_pos = FPGA_IO_ENC_Position(axis);
                    vel_write_enable(axis, 1u);
                }
                s->probe.elapsed_ms++;
                s->out_v = 0.0f;
                FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                return;
            }
            const uint16_t run_ms = (uint16_t)(s->probe.elapsed_ms - VEL_CTRL_EN_PENDING_MS);
            float u_probe = 0.05f + 0.0025f * (float)run_ms;
            if (u_probe > VEL_CTRL_DIR_PROBE_MAX_V) u_probe = VEL_CTRL_DIR_PROBE_MAX_V;
            s->probe.peak_v = u_probe;
            const uint32_t cur_pos = FPGA_IO_ENC_Position(axis);
            uint32_t umod = (cur_pos - s->probe_start_pos) & (VEL_CTRL_ENC_MODULO - 1u);
            int32_t d = (int32_t)umod;
            if (d >= (int32_t)(VEL_CTRL_ENC_MODULO >> 1)) d -= (int32_t)VEL_CTRL_ENC_MODULO;
            const float delta_deg = (float)((double)d * (360.0 / (double)VEL_CTRL_ENC_MODULO));
            s->probe.delta_deg = delta_deg;
            s->probe.elapsed_ms++;
            if (delta_deg >= VEL_CTRL_DIR_PROBE_DEG) {
                s->probe.state = VEL_DIR_PROBE_MATCHED;
                s->probe.completed_flag = 1u;
                s->out_v = 0.0f;
                vel_write_enable(axis, 0u);
                FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                return;
            }
            if (delta_deg <= -VEL_CTRL_DIR_PROBE_DEG) {
                s->probe.state = VEL_DIR_PROBE_REVERSED;
                s->probe.completed_flag = 1u;
                s->out_v = 0.0f;
                vel_write_enable(axis, 0u);
                FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                return;
            }
            if (run_ms >= VEL_CTRL_DIR_PROBE_MAX_MS) {
                s->probe.state = VEL_DIR_PROBE_NO_MOTION;
                s->probe.completed_flag = 1u;
                s->out_v = 0.0f;
                vel_write_enable(axis, 0u);
                FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
                return;
            }
            s->out_v = u_probe;
            FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(FPGA_IO_DAC_Voltage(axis, u_probe)));
            return;
        }
        /* 未使能：输出0V，控制器保持清零（斜坡从0软起） */
        s->target_ramp = 0.0f;
        s->shaped_target = 0u;
        s->fast_target = 0u;
        s->ramp_velocity=s->ramp_acceleration=0;
        s->diag.p_term=s->diag.i_candidate=s->diag.d_term=s->diag.unclamped=s->diag.command_acceleration=s->diag.command_used=0;
        s->i = 0.0f;
        TT_IntegralFeedbackReset(&s->integral_feedback);
        vel_reset_derivative(s);
        TT_PIDReset(&s->pid_memory);
    }

    s->out_v = (s->enabled != 0u) ? u : 0.0f;
    FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(FPGA_IO_DAC_Voltage(axis, s->out_v)));
}

void VelCtrl_SetIntegratorHoldAxis(uint8_t axis, uint8_t hold)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0) s->integrator_hold = hold ? 1u : 0u;
}

void VelCtrl_SetIntegralDeadbandAxis(uint8_t axis, float width_dps)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0 && vel_legacy_terminal_axis(axis)) {
        s->terminal_release_request = 0u;
        s->integral_deadband = (s->fast_target &&
            isfinite(width_dps) && width_dps > 0.0f) ?
            fminf(width_dps, VEL_CTRL_TARGET_LIMIT) : 0.0f;
    }
}

void VelCtrl_SetTerminalReleaseAxis(uint8_t axis, uint8_t request)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0 && vel_legacy_terminal_axis(axis))
        s->terminal_release_request = ((axis == 0u ? VEL_CTRL_CH0_TERMINAL_RELEASE_ENABLE :
                                                    VEL_CTRL_CH2_TERMINAL_RELEASE_ENABLE) &&
            s->fast_target &&
            s->integral_deadband > 0.0f && request) ? 1u : 0u;
}

void VelCtrl_SetBiasRecoveryAxis(uint8_t axis, int8_t direction)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0 && vel_cascaded_axis(axis))
        s->bias_recovery_direction = direction > 0 ? 1 : direction < 0 ? -1 : 0;
}

void VelCtrl_SetOutputHoldAxis(uint8_t axis, uint8_t hold)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    s->output_hold = hold;
    if (hold != 0u) {
        s->shaped_target = 0u;
        s->fast_target = 0u;
    }
}

void VelCtrl_PublishExternalOutputAxis(uint8_t axis,float volts)
{
    VelCtrl_State_t * const s=vel_state(axis);
    if(s!=0&&s->enabled&&s->output_hold&&isfinite(volts))s->out_v=volts;
}

void VelCtrl_SeedIntegratorAxis(uint8_t axis,float volts)
{
    VelCtrl_State_t * const s=vel_state(axis);
    if(s!=0&&isfinite(volts)) {
        s->i=fminf(s->i_limit,fmaxf(-s->i_limit,volts));
        vel_reset_derivative(s);
        TT_PIDReset(&s->pid_memory);
        TT_IntegralFeedbackReset(&s->integral_feedback);
    }
}

static int vel_set_rate_target(uint8_t axis,float dps,uint8_t shaped)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;
    if (!isfinite(dps)) return -1;

    s->shaped_target = shaped;
    s->inertial_weight = 0.0f;
    s->inertial_sample_span = 1u;
    s->fast_target = 0u;
    s->integrator_hold = 0u; /* Explicit rate command must not inherit position I hold. */
    s->integral_deadband = 0.0f;
    s->terminal_release_request = 0u;
    s->terminal_brake_command = 0u;
    s->bias_recovery_direction = 0;

    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s->target_set = dps;
    return 0;
}

int VelCtrl_SetTargetAxis(uint8_t axis,float dps)
{
    return vel_set_rate_target(axis,dps,0u);
}

int VelCtrl_SetShapedTargetAxis(uint8_t axis,float dps)
{
    return vel_set_rate_target(axis,dps,1u);
}

int VelCtrl_SetStabilizationTargetAxis(uint8_t axis,float dps,float inertial_dps,float weight,
                                      uint8_t hold_integrator)
{
    if (vel_set_rate_target(axis,dps,1u) != 0) return -1;
    VelCtrl_State_t * const s = vel_state(axis);
    s->integrator_hold = hold_integrator != 0u;
    if (!isfinite(inertial_dps) || !(weight > 0.0f)) return 0;
    s->inertial_rate = inertial_dps;
    s->inertial_weight = weight < 1.0f ? weight : 1.0f;
    return 0;
}

void VelCtrl_SetStabilizationRateSpanAxis(uint8_t axis, uint16_t span_ms)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;
    s->inertial_sample_span = span_ms > VEL_CTRL_MAX_SAMPLE_SPAN ? VEL_CTRL_MAX_SAMPLE_SPAN : span_ms;
}

void VelCtrl_SetTargetFastAxis(uint8_t axis, float dps)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;
    if (!isfinite(dps)) dps = 0.0f;
    s->shaped_target = 0u;
    s->terminal_brake_command = 0u;
    s->integral_deadband = 0.0f;
    s->terminal_release_request = 0u; /* Position writer must opt in for each command. */

    /* 位置环每拍调用：目标无额外VEL模式斜坡，避免重复滞后。
     * pos_ctrl的主参考受运动参数约束；末端反馈制动候选允许更快纠偏。
     * 实际指令变化率由diag.command_acceleration按消费值差分记录。 */
    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s->target_set = dps;
    s->target_ramp = dps;
    s->ramp_velocity=dps;s->ramp_acceleration=0;
    s->fast_target = (s->enabled != 0u && s->output_hold == 0u) ? 1u : 0u;
}

void VelCtrl_MarkTerminalBrakeAxis(uint8_t axis,uint8_t active)
{
    VelCtrl_State_t * const s=vel_state(axis);
    if (s!=0) s->terminal_brake_command=(s->fast_target && active)?1u:0u;
}

int VelCtrl_SetAccelerationAxis(uint8_t axis, float dps2)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;

    if (!isfinite(dps2) || dps2 < 0.001f || dps2 > 100000.0f) return -1;
    s->target_acceleration = dps2;
    return 0;
}

void VelCtrl_ResetIntegratorAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    /* 位置环旁路速度环期间每拍调用：积分与D记忆保持清零，
     * 防止旁路期间隐秘积甩、切回速度环时残量甩出。 */
    s->i = 0.0f;
    TT_IntegralFeedbackReset(&s->integral_feedback);
    s->integrator_hold = 0u;
    s->integral_deadband = 0.0f;
    s->terminal_release_request = 0u;
    vel_reset_derivative(s);
    TT_PIDReset(&s->pid_memory);
}

void VelCtrl_SetILimitAxis(uint8_t axis, float lim_v)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    if (!isfinite(lim_v)) return;
    if (lim_v < 0.0f) lim_v = 0.0f;
    s->i_limit = lim_v;
}

int VelCtrl_SetPidAxis(uint8_t axis, float kp, float ki, float kd)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;

    if(axis==0u && VEL_CTRL_CH0_PID_CORE){
        if(!isfinite(kp)||!isfinite(ki)||!isfinite(kd)||kp<0||ki<0||kd<0)return -1;
#if !defined(TT_HOST_TEST)
        const uint32_t mask=__get_PRIMASK();__disable_irq();
#endif
        s->kp=kp;s->ki=ki;s->kd=kd;
#if !defined(TT_HOST_TEST)
        __set_PRIMASK(mask);
#endif
        return 0;
    }
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) ||
        kp < 0.0f || ki < 0.0f || kd < 0.0f) {
        return -1;
    }
    s->kp = kp;
    s->ki = ki;
    s->kd = kd;
    return 0;
}

int VelCtrl_EnableAxis(uint8_t axis, uint8_t en)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;

#if FPGA_IO_CH0_SYNC_DIAG_ONLY
    vel_stop_internal(axis, s);
    return (en != 0u) ? -1 : 0;
#else
    if (en != 0u) {
#if !VEL_CTRL_CH0_OUTPUT_CONFIRMED
        if (axis == 0u) {
            vel_stop_internal(axis, s);
            return -1;
        }
#endif
        if (FPGA_IO_Ready() == 0u || FPGA_IO_Fault() != 0u || !FPGA_IO_DirectionsMatchedAxis(axis)) {
            vel_stop_internal(axis, s);
            return -1;
        }
#if FPGA_IO_CH0_SYNC_CLOSED_LOOP || FPGA_IO_CH2_SYNC_CLOSED_LOOP
        if (FPGA_IO_ENC_SyncClosedLoop(axis)) {
            const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);
            const int fresh = vel_has_new_sample(s, e);
            if (!FPGA_IO_ENC_FeedbackValid(e) ||
                (!fresh && (s->vel_first || s->freeze_ms >= VEL_CTRL_WD_FREEZE_MS - 1u))) {
                return VEL_CTRL_ENABLE_FEEDBACK_INVALID;
            }
        }
#endif
        if (s->enabled != 0u) {
            return 0;                           /* 已使能，幂等 */
        }
        /* 先归零再使能：输出0V等2拍（≥2个FPGA刷新边界）再置轴使能。 */
        s->watchdog = 0u;
        s->reverse_fault = 0u;
        s->reverse_runaway_ms = 0u;
        if (s->probe.state == VEL_DIR_PROBE_RUNNING) {
            s->probe.state = VEL_DIR_PROBE_ABORTED;
            s->probe.completed_flag = 1u;
        }
        s->en_pending = VEL_CTRL_EN_PENDING_MS;
    } else {
        vel_stop_internal(axis, s);
        s->watchdog = 0u;
        s->reverse_fault = 0u;
        s->reverse_runaway_ms = 0u;
    }
    return 0;
#endif
}

void VelCtrl_GetStatusAxis(uint8_t axis, VelCtrl_Status_t *st)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (st == 0) return;
    if (s == 0) {
        memset(st, 0, sizeof(*st));
        return;
    }

    st->enabled = s->enabled;
    st->watchdog = s->watchdog;
    st->reverse_fault = s->reverse_fault;
    st->target_set = s->target_set;
    st->target_ramp = s->target_ramp;
    st->vel_dps = vel_orient(s,s->vel_filt);
    st->out_v = s->out_v;
}

int VelCtrl_StartDirectionProbeAxis(uint8_t axis, uint16_t request_id)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;
#if FPGA_IO_CH0_SYNC_DIAG_ONLY
    (void)request_id;
    return -1;
#else
#if !VEL_CTRL_CH0_OUTPUT_CONFIRMED
    if (axis == 0u) return -1;
#endif
    if (FPGA_IO_Ready() == 0u || FPGA_IO_Fault() != 0u ||
        s->enabled != 0u || s->en_pending != 0u || s->probe.state == VEL_DIR_PROBE_RUNNING)
        return -1;
    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(axis);
    if (e->online == 0u || (e->status & ((1u << 4) | (1u << 9)))) return -1;
    if (fabsf(vel_orient(s, s->vel_filt)) > 0.5f) return -1;
#if !defined(TT_HOST_TEST)
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
#endif
    memset(&s->probe, 0, sizeof(s->probe));
    s->probe.request_id = request_id;
    s->probe.state = VEL_DIR_PROBE_RUNNING;
    s->probe_start_pos = FPGA_IO_ENC_Position(axis);
#if !defined(TT_HOST_TEST)
    __DMB();
    __set_PRIMASK(mask);
#endif
    return 0;
#endif
}

void VelCtrl_AbortDirectionProbeAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;
    if (s->probe.state == VEL_DIR_PROBE_RUNNING) {
        vel_stop_internal(axis, s);
        FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(0.0f));
    }
}

void VelCtrl_GetDirectionProbeAxis(uint8_t axis, VelCtrl_DirProbe_t *out)
{
    const VelCtrl_State_t * const s = vel_state(axis);
    if (out == 0) return;
    if (s == 0) {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = s->probe;
}

void VelCtrl_ClearDirectionProbeCompletedAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0) s->probe.completed_flag = 0u;
}

/* Legacy entrypoints address CH2. */
void VelCtrl_Init(void)
{
    VelCtrl_InitAxis(2u);
}

void VelCtrl_1msIsr(void)
{
    VelCtrl_1msIsrAxis(2u);
}

void VelCtrl_SetOutputHold(uint8_t hold)
{
    VelCtrl_SetOutputHoldAxis(2u, hold);
}

int VelCtrl_SetTarget(float dps)
{
    return VelCtrl_SetTargetAxis(2u, dps);
}

void VelCtrl_SetTargetFast(float dps)
{
    VelCtrl_SetTargetFastAxis(2u, dps);
}

int VelCtrl_SetAcceleration(float dps2)
{
    return VelCtrl_SetAccelerationAxis(2u, dps2);
}

void VelCtrl_ResetIntegrator(void)
{
    VelCtrl_ResetIntegratorAxis(2u);
}

void VelCtrl_SetILimit(float lim_v)
{
    VelCtrl_SetILimitAxis(2u, lim_v);
}

int VelCtrl_SetPid(float kp, float ki, float kd)
{
    return VelCtrl_SetPidAxis(2u, kp, ki, kd);
}

int VelCtrl_SetStabilizationPidAxis(uint8_t axis, float kp, float ki, float kd)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || kp < 0.0f || ki < 0.0f || kd < 0.0f)
        return -1;
#if !defined(TT_HOST_TEST)
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
#endif
    s->stab_kp = kp;
    s->stab_ki = ki;
    s->stab_kd = kd;
    s->stab_pid_custom = 1u;
#if !defined(TT_HOST_TEST)
    __DMB();
    __set_PRIMASK(mask);
#endif
    return 0;
}

void VelCtrl_GetStabilizationPidAxis(uint8_t axis, float *kp, float *ki, float *kd, uint8_t *custom)
{
    const VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) {
        if (kp) *kp = 0.0f;
        if (ki) *ki = 0.0f;
        if (kd) *kd = 0.0f;
        if (custom) *custom = 0u;
        return;
    }
    const uint8_t is_custom = s->stab_pid_custom;
    if (kp) *kp = is_custom ? s->stab_kp : s->kp;
    if (ki) *ki = is_custom ? s->stab_ki : s->ki;
    if (kd) *kd = is_custom ? s->stab_kd : s->kd;
    if (custom) *custom = is_custom;
}

int VelCtrl_Enable(uint8_t en)
{
    return VelCtrl_EnableAxis(2u, en);
}

void VelCtrl_GetStatus(VelCtrl_Status_t *st)
{
    VelCtrl_GetStatusAxis(2u, st);
}


void VelCtrl_GetConfigAxis(uint8_t axis,VelCtrl_Config_t *cfg){
    VelCtrl_State_t *s=vel_state(axis);if(!cfg)return;memset(cfg,0,sizeof(*cfg));if(!s)return;
    cfg->kp=s->kp;cfg->ki=s->ki;cfg->kd=s->kd;cfg->acceleration=s->target_acceleration;
    cfg->jerk=s->jerk;cfg->i_limit=s->i_limit;cfg->shape=s->shape;cfg->enable_pending=s->en_pending;
    cfg->lpf_alpha=(axis==0u && VEL_CTRL_CH0_AVERAGE_ENABLE)?VEL_CTRL_AVERAGE_MARKER:vel_feedback_alpha(axis);
#if VEL_CTRL_CH0_PLL_ENABLE
    if (axis == 0u) cfg->lpf_alpha = TT_VEL_PLL_BANDWIDTH_RAD_S;
#endif
}
void VelCtrl_GetDiagnosticsAxis(uint8_t axis,VelCtrl_Diagnostics_t *diag){
    VelCtrl_State_t *s=vel_state(axis);if(!diag)return;memset(diag,0,sizeof(*diag));
    if(s){*diag=s->diag;diag->raw_velocity=vel_orient(s,s->diag.raw_velocity);}
}
int VelCtrl_SetJerkAxis(uint8_t axis,float jerk){
    VelCtrl_State_t *s=vel_state(axis);if(!s||!isfinite(jerk)||jerk<.001f||jerk>10000000.f||s->enabled||s->en_pending)return -1;
    s->jerk=jerk;return 0;
}
int VelCtrl_SetShapeAxis(uint8_t axis,uint8_t shape){
    VelCtrl_State_t *s=vel_state(axis);if(!s||shape>1||s->enabled||s->en_pending)return -1;
    s->shape=shape;s->ramp_velocity=s->target_ramp;s->ramp_acceleration=0;return 0;
}
