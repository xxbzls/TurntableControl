/*=============================================================================
 * 速度闭环模块实现（纯PID）
 *
 * 调用约定：VelCtrl_1msIsr() 仅由 TIM1 1ms 中断在 FPGA_IO_1msIsrService()
 * 之后调用——本拍编码器缓存已刷新，输出直写 DAC2 影子（fpga_io 的周期写
 * 已对 ch2 让位），下一个 FPGA 刷新边界生效。
 * 主循环接口（SetTarget/SetPid/Enable）与中断并发：被写变量均为对齐的
 * float/uint8 单写，Cortex-M7 天然原子；SetPid 三个参数非同时生效
 * （最坏1拍内混用新旧值），对调参无影响，特此说明不做加锁。
 *============================================================================*/
#include "vel_ctrl.h"
#include "gpio.h"
#include "../fpga_io/fpga_io.h"

/* ---- PID参数与目标（主循环写/ISR读，单写原子） ---- */
static float   s_kp = VEL_CTRL_DEF_KP;
static float   s_ki = VEL_CTRL_DEF_KI;
static float   s_kd = VEL_CTRL_DEF_KD;
static float   s_target_set;                  /* 用户设定目标 */
static float   s_target_ramp;                 /* 斜坡后目标 */

/* ---- 控制器内部状态（仅ISR访问） ---- */
static float   s_i;                           /* 积分项（V） */
static float   s_err_last;                    /* 上拍误差（D项） */
static float   s_out_v;                       /* 当前输出电压 */
static uint8_t s_enabled;                     /* PC10已置高，闭环输出中 */
static uint8_t s_en_pending;                  /* 使能时序等待拍数 */
static uint8_t s_watchdog;                    /* 看门狗停机标志（ENABLE清除） */
static float   s_i_limit = VEL_CTRL_I_LIMIT_DEF;  /* 积分输出限幅（位置终段收紧用） */
static uint8_t s_output_hold;                 /* 1=屏蔽内环输出（位置直出模式：
                                              * 不积分不写DAC，DAC归pos_ctrl独写） */

/* ---- CH2测速（25位模差分+一阶低通） ---- */
static uint16_t s_last_seq;
static uint32_t s_last_pos;
static uint8_t  s_vel_first = 1u;
static float    s_vel_filt;

/* ---- 看门狗 ---- */
static uint16_t s_wd_seq_now;                 /* 上拍sample_seq */
static uint16_t s_freeze_ms;                  /* seq冻结持续ms */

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

/* 停机（ISR/主循环均可达的公共路径）：PC10拉低+输出0V+控制器清零。 */
static void vel_stop_internal(void)
{
    s_enabled = 0u;
    s_en_pending = 0u;
    s_i = 0.0f;
    s_err_last = 0.0f;
    s_target_ramp = 0.0f;
    s_out_v = 0.0f;
    HAL_GPIO_WritePin(F_OUTER_ENABLE_OUT_GPIO_Port, F_OUTER_ENABLE_OUT_Pin,
                      GPIO_PIN_RESET);
}

void VelCtrl_Init(void)
{
    vel_stop_internal();
    s_watchdog = 0u;
    s_vel_first = 1u;
    s_vel_filt = 0.0f;
    s_freeze_ms = 0u;
    s_wd_seq_now = 0u;
    s_target_set = 0.0f;
    s_kp = VEL_CTRL_DEF_KP;
    s_ki = VEL_CTRL_DEF_KI;
    s_kd = VEL_CTRL_DEF_KD;
    s_i_limit = VEL_CTRL_I_LIMIT_DEF;
    s_output_hold = 0u;
    /* 上电确保DAC2输出0V（请求语义，≤2ms生效） */
    FPGA_IO_DAC_Set(2u, vel_volt_to_code(0.0f));
}

/* CH2测速：25位模差分（天然处理过零）+ 按sample_seq差折算 + 一阶低通。 */
static void vel_measure(const FPGA_IO_Enc_t *e)
{
    uint16_t dseq = (uint16_t)(e->sample_seq - s_last_seq);

    if (s_vel_first != 0u) {
        s_vel_first = 0u;
        s_last_seq = e->sample_seq;
        s_last_pos = e->position;
        s_vel_filt = 0.0f;
        return;
    }
    if (dseq == 0u) {
        return;                                 /* 无新样本：速度保持 */
    }
    if (dseq <= 20u) {
        uint32_t umod = (e->position - s_last_pos) & (VEL_CTRL_ENC_MODULO - 1u);
        int32_t  d = (int32_t)umod;
        float    v;

        if (d >= (int32_t)(VEL_CTRL_ENC_MODULO >> 1)) {
            d -= (int32_t)VEL_CTRL_ENC_MODULO;
        }
        v = (float)d * (360.0f / (float)VEL_CTRL_ENC_MODULO) * (1000.0f / (float)dseq);
        s_vel_filt += VEL_CTRL_VEL_LPF_ALPHA * (v - s_vel_filt);
    }
    /* dseq>20：停采/重配置后的无效时间基准，仅重建基准不出速度 */
    s_last_seq = e->sample_seq;
    s_last_pos = e->position;
}

void VelCtrl_1msIsr(void)
{
    const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(2u);
    float u = 0.0f;

    /* 看门狗：sample_seq冻结>VEL_CTRL_WD_FREEZE_MS → 自动停机（防飞车） */
    if (e->sample_seq == s_wd_seq_now) {
        if (s_freeze_ms < 0xFFFFu) s_freeze_ms++;
    } else {
        s_wd_seq_now = e->sample_seq;
        s_freeze_ms = 0u;
    }
    if (s_freeze_ms >= VEL_CTRL_WD_FREEZE_MS) {
        if (s_enabled != 0u || s_en_pending != 0u) {
            vel_stop_internal();
            s_watchdog = 1u;
        }
    }

    /* 测速（使能与否都测，供STATUS与STREAM观测） */
    vel_measure(e);

    /* 使能时序：0V已写，等2拍（≥2个FPGA刷新边界）再置PC10 */
    if (s_en_pending != 0u) {
        s_en_pending--;
        if (s_en_pending == 0u) {
            HAL_GPIO_WritePin(F_OUTER_ENABLE_OUT_GPIO_Port,
                              F_OUTER_ENABLE_OUT_Pin, GPIO_PIN_SET);
            s_enabled = 1u;
        }
    }

    if (s_output_hold != 0u) {
        /* 位置直出模式：内环输出路径整体屏蔽（不积分不写DAC）。
         * DAC2每拍仅由pos_ctrl一个写者——消除双写竞态（1ms刷新边界
         * 偶尔落在两写之间时，陈旧/饱和的内环输出会泄漏到真实输出） */
        s_target_ramp = 0.0f;
        s_i = 0.0f;
        s_err_last = 0.0f;
        s_out_v = 0.0f;
        return;
    }

    if (s_enabled != 0u) {
        /* 目标斜坡：每ms最多变VEL_CTRL_TARGET_ACC（°/s） */
        if (s_target_ramp < s_target_set) {
            s_target_ramp += VEL_CTRL_TARGET_ACC;
            if (s_target_ramp > s_target_set) s_target_ramp = s_target_set;
        } else if (s_target_ramp > s_target_set) {
            s_target_ramp -= VEL_CTRL_TARGET_ACC;
            if (s_target_ramp < s_target_set) s_target_ramp = s_target_set;
        }

        /* PID（1ms）：P+I(clamping抗饱和)+D */
        {
            float err = s_target_ramp - s_vel_filt;
            float p = s_kp * err;
            float d = s_kd * (err - s_err_last) * 1000.0f;
            float i_new = s_i + s_ki * err * 0.001f;
            float sat;

            s_err_last = err;
            /* 条件积分限幅（位置终段收紧用）：限住积分储能在摩擦死区
             * 里的充放电，消除换向拖尾极限环 */
            if (i_new > s_i_limit)       i_new = s_i_limit;
            else if (i_new < -s_i_limit) i_new = -s_i_limit;

            u = p + i_new + d;
            sat = u;
            if (sat > VEL_CTRL_OUT_V_LIMIT) {
                sat = VEL_CTRL_OUT_V_LIMIT;
                if (i_new > s_i) i_new = s_i;   /* 输出饱和且误差同号→冻结积分 */
            } else if (sat < -VEL_CTRL_OUT_V_LIMIT) {
                sat = -VEL_CTRL_OUT_V_LIMIT;
                if (i_new < s_i) i_new = s_i;
            }
            s_i = i_new;
            u = sat;
        }
    } else {
        /* 未使能：输出0V，控制器保持清零（斜坡从0软起） */
        s_target_ramp = 0.0f;
        s_i = 0.0f;
        s_err_last = 0.0f;
    }

    s_out_v = (s_enabled != 0u) ? u : 0.0f;
    FPGA_IO_DAC_WriteIsr(2u, vel_volt_to_code(s_out_v));
}

void VelCtrl_SetOutputHold(uint8_t hold)
{
    s_output_hold = hold;
}

int VelCtrl_SetTarget(float dps)
{
    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s_target_set = dps;
    return 0;
}

void VelCtrl_SetTargetFast(float dps)
{
    /* 位置环每拍调用：目标无斜坡直达（轨迹自身含加速度限制）。
     * pos_ctrl已完成规划及最终指令加减速限幅，同时设set与ramp，
     * 避免内部VEL模式斜坡对位置运动指令产生附加滞后。 */
    if (dps > VEL_CTRL_TARGET_LIMIT)  dps = VEL_CTRL_TARGET_LIMIT;
    if (dps < -VEL_CTRL_TARGET_LIMIT) dps = -VEL_CTRL_TARGET_LIMIT;
    s_target_set = dps;
    s_target_ramp = dps;
}

void VelCtrl_ResetIntegrator(void)
{
    /* 位置环旁路速度环期间每拍调用：积分与D记忆保持清零，
     * 防止旁路期间隐秘积甩、切回速度环时残量甩出。 */
    s_i = 0.0f;
    s_err_last = 0.0f;
}

void VelCtrl_SetILimit(float lim_v)
{
    if (lim_v < 0.0f) lim_v = 0.0f;
    s_i_limit = lim_v;
}

int VelCtrl_SetPid(float kp, float ki, float kd)
{
    if (kp < 0.0f || ki < 0.0f || kd < 0.0f) {
        return -1;
    }
    s_kp = kp;
    s_ki = ki;
    s_kd = kd;
    return 0;
}

int VelCtrl_Enable(uint8_t en)
{
    if (en != 0u) {
        if (s_enabled != 0u) {
            return 0;                           /* 已使能，幂等 */
        }
        /* 先归零再使能：输出0V等2拍（≥2个FPGA刷新边界）再置PC10 */
        s_watchdog = 0u;
        s_en_pending = VEL_CTRL_EN_PENDING_MS;
    } else {
        vel_stop_internal();
    }
    return 0;
}

void VelCtrl_GetStatus(VelCtrl_Status_t *st)
{
    if (st == 0) {
        return;
    }
    st->enabled = s_enabled;
    st->watchdog = s_watchdog;
    st->target_set = s_target_set;
    st->target_ramp = s_target_ramp;
    st->vel_dps = s_vel_filt;
    st->out_v = s_out_v;
}
