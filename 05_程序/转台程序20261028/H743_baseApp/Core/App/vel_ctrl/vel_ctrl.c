/*=============================================================================
 * 速度闭环模块实现（纯PID）
 *
 * 调用约定：VelCtrl_1msIsrAxis(axis) 仅由 TIM1 1ms 中断在
 * FPGA_IO_1msIsrService() 之后调用；按轴直写 DAC0/DAC2 影子，
 * 下一个 FPGA 刷新边界生效。无 Axis 后缀的旧接口固定操作 CH2。
 * 主循环接口（SetTarget/SetPid/Enable）与中断并发：被写变量均为对齐的
 * float/uint8 单写，Cortex-M7 天然原子；SetPid 三个参数非同时生效
 * （最坏1拍内混用新旧值），对调参无影响，特此说明不做加锁。
 *============================================================================*/
#include "vel_ctrl.h"
#include "gpio.h"
#include "../fpga_io/fpga_io.h"
#include <math.h>
#include <string.h>

/* Every control and measurement state belongs to one physical axis.
 * No shared current-axis selector: main-loop calls cannot redirect an ISR. */
typedef struct {
    float kp, ki, kd;
    float target_set, target_ramp;
    float target_acceleration,jerk;
    double ramp_velocity,ramp_acceleration;
    uint8_t shape;
    uint8_t fast_target; /* Diagnostic marker only; no control-state change. */
    VelCtrl_Diagnostics_t diag;
    float i, err_last, out_v;
    uint8_t enabled, en_pending, watchdog;
    float i_limit;
    uint8_t output_hold;
    uint8_t integrator_hold; /* Keep learned load bias; P/D and DAC remain active. */
    int8_t bias_recovery_direction;
    uint16_t last_seq;
    uint32_t last_pos;
    uint8_t vel_first;
    float vel_filt;
    uint16_t wd_seq_now, freeze_ms;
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

/* 电压(V)→DAC码：运放输出-5~+5V线性映射芯片0~2.5V（0x0000~0xFFFF）。 */
static uint16_t vel_volt_to_code(float v)
{
    int c;
    if (v > VEL_CTRL_OUT_V_LIMIT)  v = VEL_CTRL_OUT_V_LIMIT;
    if (v < -VEL_CTRL_OUT_V_LIMIT) v = -VEL_CTRL_OUT_V_LIMIT;
    c = (int)((v + 5.0f) * 6553.5f);
    if (c < 0) c = 0;
    if (c > 65535) c = 65535;
    return (uint16_t)c;
}

/* 停机：对应轴使能拉低并清控制状态；DAC归零沿用后续ISR输出路径。 */
static void vel_stop_internal(uint8_t axis, VelCtrl_State_t *s)
{
    s->enabled = 0u;
    s->en_pending = 0u;
    s->i = 0.0f;
    s->integrator_hold = 0u;
    s->bias_recovery_direction = 0;
    s->err_last = 0.0f;
    s->target_ramp = 0.0f;
    s->fast_target = 0u;
    s->ramp_velocity = s->ramp_acceleration = 0.0;
    memset(&s->diag,0,sizeof(s->diag));
    s->out_v = 0.0f;
    vel_write_enable(axis, 0u);
}

void VelCtrl_InitAxis(uint8_t axis)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    vel_stop_internal(axis, s);
    s->watchdog = 0u;
    s->vel_first = 1u;
    s->vel_filt = 0.0f;
    s->freeze_ms = 0u;
    s->wd_seq_now = 0u;
    s->target_set = 0.0f;
    s->target_acceleration = VEL_CTRL_DEF_ACC_DPS2;
    s->jerk = VEL_CTRL_DEF_JERK_DPS3;
    s->shape = axis==0u?1u:0u;
    s->kp = VEL_CTRL_DEF_KP;
    s->ki = VEL_CTRL_DEF_KI;
    s->kd = VEL_CTRL_DEF_KD;
    s->i_limit = VEL_CTRL_I_LIMIT_DEF;
    s->output_hold = 0u;
    /* 上电确保对应轴DAC输出0V（请求语义，≤2ms生效） */
    FPGA_IO_DAC_Set(axis, vel_volt_to_code(0.0f));
}

/* 两轴均用25位模差分（天然处理过零）+ sample_seq差折算 + 一阶低通。 */
static void vel_measure(VelCtrl_State_t *s, const FPGA_IO_Enc_t *e)
{
    uint16_t dseq = (uint16_t)(e->sample_seq - s->last_seq);
    s->diag.sample_delta=dseq<=20u?dseq:0u; /* Rejected gaps are not new speed computations. */

    if (s->vel_first != 0u) {
        s->vel_first = 0u;
        s->diag.sample_delta=0;
        s->last_seq = e->sample_seq;
        s->last_pos = e->position;
        s->vel_filt = 0.0f;
        return;
    }
    if (dseq == 0u) {
        return;                                 /* 无新样本：速度保持 */
    }
    if (dseq <= 20u) {
        uint32_t umod = (e->position - s->last_pos) & (VEL_CTRL_ENC_MODULO - 1u);
        int32_t  d = (int32_t)umod;
        float    v;

        if (d >= (int32_t)(VEL_CTRL_ENC_MODULO >> 1)) {
            d -= (int32_t)VEL_CTRL_ENC_MODULO;
        }
        v = (float)d * (360.0f / (float)VEL_CTRL_ENC_MODULO) * (1000.0f / (float)dseq);
        s->diag.raw_velocity=v;
        s->vel_filt += VEL_CTRL_VEL_LPF_ALPHA * (v - s->vel_filt);
    }
    /* dseq>20：停采/重配置后的无效时间基准，仅重建基准不出速度 */
    s->last_seq = e->sample_seq;
    s->last_pos = e->position;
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
    float u = 0.0f;
    s->diag.bias_recovery = 0u;

    if (FPGA_IO_Ready() == 0u) {
        vel_stop_internal(axis, s);
        return;
    }

    /* 看门狗：sample_seq冻结>VEL_CTRL_WD_FREEZE_MS → 自动停机（防飞车） */
    if (e->sample_seq == s->wd_seq_now) {
        if (s->freeze_ms < 0xFFFFu) s->freeze_ms++;
    } else {
        s->wd_seq_now = e->sample_seq;
        s->freeze_ms = 0u;
    }
    if (s->freeze_ms >= VEL_CTRL_WD_FREEZE_MS) {
        if (s->enabled != 0u || s->en_pending != 0u) {
            vel_stop_internal(axis, s);
            s->watchdog = 1u;
        }
    }

    /* 测速（使能与否都测，供STATUS与STREAM观测） */
    vel_measure(s, e);

    /* 使能时序：0V已写，等2拍（≥2个FPGA刷新边界）再置对应轴使能。 */
    if (s->en_pending != 0u) {
        s->en_pending--;
        if (s->en_pending == 0u) {
            vel_write_enable(axis, 1u);
            s->enabled = 1u;
        }
    }

    if (s->output_hold != 0u) {
        /* 位置直出模式：内环输出路径整体屏蔽（不积分不写DAC）。
         * 对应轴DAC每拍仅由pos_ctrl一个写者——消除双写竞态（1ms刷新边界
         * 偶尔落在两写之间时，陈旧/饱和的内环输出会泄漏到真实输出） */
        s->target_ramp = 0.0f;
        s->fast_target = 0u;
        s->ramp_velocity=s->ramp_acceleration=0;
        s->diag.p_term=s->diag.i_candidate=s->diag.d_term=s->diag.unclamped=s->diag.command_acceleration=s->diag.command_used=0;
        s->i = 0.0f;
        s->err_last = 0.0f;
        s->out_v = 0.0f;
        return;
    }

    if (s->enabled != 0u) {
        /* 速度模式目标斜坡：每ms变化量=设置的加速度(°/s²)×0.001s。 */
        const float previous_command=s->target_ramp;
        if(s->shape){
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
        s->diag.command_acceleration=s->fast_target?
            (s->target_ramp-s->diag.command_used)*1000.f:
            s->shape?(float)s->ramp_acceleration:(s->target_ramp-previous_command)*1000.f;
        s->diag.command_used=s->target_ramp;
        /* PID（1ms）：P+I(clamping抗饱和)+D */
        {
            float err = s->target_ramp - s->vel_filt;
            float p = s->kp * err;
            float d = s->kd * (err - s->err_last) * 1000.0f;
            float i_new = s->integrator_hold ? s->i : s->i + s->ki * err * 0.001f;
            float sat;

            /* A stalled terminal correction can inherit the opposite travel
             * bias. Unwind that bias gradually, never add reinforcing bias,
             * never clear the supporting integral on arrival. The position
             * loop withdraws this hint as soon as encoder progress resumes. */
            if (axis == 0u && !s->integrator_hold &&
                (float)s->bias_recovery_direction * s->i < 0.0f) {
                i_new += (float)s->bias_recovery_direction *
                         VEL_CTRL_CH0_BIAS_RECOVERY_VPS * 0.001f;
                if (i_new * s->i < 0.0f) i_new = 0.0f;
                s->diag.bias_recovery = 1u;
            }

            s->err_last = err;
            /* 条件积分限幅（位置终段收紧用）：限住积分储能在摩擦死区
             * 里的充放电，消除换向拖尾极限环 */
            if (i_new > s->i_limit)       i_new = s->i_limit;
            else if (i_new < -s->i_limit) i_new = -s->i_limit;

            u = p + i_new + d;
            s->diag.p_term=p;s->diag.i_candidate=i_new;s->diag.d_term=d;s->diag.unclamped=u;
            sat = u;
            if (sat > VEL_CTRL_OUT_V_LIMIT) {
                sat = VEL_CTRL_OUT_V_LIMIT;
                if (i_new > s->i) i_new = s->i;   /* 输出饱和且误差同号→冻结积分 */
            } else if (sat < -VEL_CTRL_OUT_V_LIMIT) {
                sat = -VEL_CTRL_OUT_V_LIMIT;
                if (i_new < s->i) i_new = s->i;
            }
            s->i = i_new;
            u = sat;
        }
    } else {
        /* 未使能：输出0V，控制器保持清零（斜坡从0软起） */
        s->target_ramp = 0.0f;
        s->fast_target = 0u;
        s->ramp_velocity=s->ramp_acceleration=0;
        s->diag.p_term=s->diag.i_candidate=s->diag.d_term=s->diag.unclamped=s->diag.command_acceleration=s->diag.command_used=0;
        s->i = 0.0f;
        s->err_last = 0.0f;
    }

    s->out_v = (s->enabled != 0u) ? u : 0.0f;
    FPGA_IO_DAC_WriteIsr(axis, vel_volt_to_code(s->out_v));
}

void VelCtrl_SetIntegratorHoldAxis(uint8_t axis, uint8_t hold)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0) s->integrator_hold = hold ? 1u : 0u;
}

void VelCtrl_SetBiasRecoveryAxis(uint8_t axis, int8_t direction)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s != 0 && axis == 0u)
        s->bias_recovery_direction = direction > 0 ? 1 : direction < 0 ? -1 : 0;
}

void VelCtrl_SetOutputHoldAxis(uint8_t axis, uint8_t hold)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    s->output_hold = hold;
    if (hold != 0u) s->fast_target = 0u;
}

int VelCtrl_SetTargetAxis(uint8_t axis, float dps)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;

    s->fast_target = 0u;
    s->integrator_hold = 0u; /* Explicit rate command must not inherit position I hold. */
    s->bias_recovery_direction = 0;

    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s->target_set = dps;
    return 0;
}

void VelCtrl_SetTargetFastAxis(uint8_t axis, float dps)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    /* 位置环每拍调用：目标无斜坡直达（轨迹自身含加速度限制）。
     * pos_ctrl已完成规划及最终指令加减速限幅，同时设set与ramp，
     * 避免内部VEL模式斜坡对位置运动指令产生附加滞后。 */
    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s->target_set = dps;
    s->target_ramp = dps;
    s->ramp_velocity=dps;s->ramp_acceleration=0;
    s->fast_target = (s->enabled != 0u && s->output_hold == 0u) ? 1u : 0u;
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
    s->integrator_hold = 0u;
    s->err_last = 0.0f;
}

void VelCtrl_SetILimitAxis(uint8_t axis, float lim_v)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return;

    if (lim_v < 0.0f) lim_v = 0.0f;
    s->i_limit = lim_v;
}

int VelCtrl_SetPidAxis(uint8_t axis, float kp, float ki, float kd)
{
    VelCtrl_State_t * const s = vel_state(axis);
    if (s == 0) return -1;

    if (kp < 0.0f || ki < 0.0f || kd < 0.0f) {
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

    if (en != 0u) {
#if !VEL_CTRL_CH0_OUTPUT_CONFIRMED
        if (axis == 0u) {
            vel_stop_internal(axis, s);
            return -1;
        }
#endif
        if (FPGA_IO_Ready() == 0u) {
            vel_stop_internal(axis, s);
            return -1;
        }
        if (s->enabled != 0u) {
            return 0;                           /* 已使能，幂等 */
        }
        /* 先归零再使能：输出0V等2拍（≥2个FPGA刷新边界）再置轴使能。 */
        s->watchdog = 0u;
        s->en_pending = VEL_CTRL_EN_PENDING_MS;
    } else {
        vel_stop_internal(axis, s);
    }
    return 0;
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
    st->target_set = s->target_set;
    st->target_ramp = s->target_ramp;
    st->vel_dps = s->vel_filt;
    st->out_v = s->out_v;
}

/* Legacy entrypoints keep the original CH2 behavior. */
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
    cfg->jerk=s->jerk;cfg->lpf_alpha=VEL_CTRL_VEL_LPF_ALPHA;cfg->i_limit=s->i_limit;cfg->shape=s->shape;cfg->enable_pending=s->en_pending;
}
void VelCtrl_GetDiagnosticsAxis(uint8_t axis,VelCtrl_Diagnostics_t *diag){
    VelCtrl_State_t *s=vel_state(axis);if(!diag)return;memset(diag,0,sizeof(*diag));if(s)*diag=s->diag;
}
int VelCtrl_SetJerkAxis(uint8_t axis,float jerk){
    VelCtrl_State_t *s=vel_state(axis);if(!s||!isfinite(jerk)||jerk<.001f||jerk>10000000.f||s->enabled||s->en_pending)return -1;
    s->jerk=jerk;return 0;
}
int VelCtrl_SetShapeAxis(uint8_t axis,uint8_t shape){
    VelCtrl_State_t *s=vel_state(axis);if(!s||shape>1||s->enabled||s->en_pending)return -1;
    s->shape=shape;s->ramp_velocity=s->target_ramp;s->ramp_acceleration=0;return 0;
}
