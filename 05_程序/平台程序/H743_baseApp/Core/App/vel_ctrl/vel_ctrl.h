#ifndef __VEL_CTRL_H__
#define __VEL_CTRL_H__

#include <stdint.h>

/*=============================================================================
 * 速度闭环模块（纯PID）
 *
 * 对象：CH0方位轴和CH2横滚轴，独立PID/测速/斜坡/看门狗状态。
 *       DAC0/编码器CH0/PC12；DAC2/编码器CH2/PC10；两轴EnDat均为25位。
 *       无Axis后缀接口固定操作CH2；CH0须先确认接线才能使能。
 * 结构：目标斜坡 → PID（Kp/Ki/Kd，clamping抗饱和）→ DAC → 驱动器 → 电机
 *       ← 对应轴编码器测速（默认一阶低通，CH0对照工程可选择其他估计器）。
 * 节拍：1ms，FPGA_IO_1msIsrService() 之后依次调用两轴1msIsrAxis。
 *
 * 设计原则：只有一个PID，没有模式状态机/前馈/摩擦补偿。
 * 默认参数为历史工程初值：Kp=0.001、Ki=0.02、Kd=0。
 * 现场参数以Flash加载及实际回读为准。历史同款设备的测试说明不能
 * 作为本机速度范围、稳速精度或零超调的验证结果。
 *
 * 调参口径：
 *   Kp 加大 → 反应快、抗扰强，过大振荡（每0.001即误差100°/s出0.1V）；
 *   Ki 加大 → 消稳态差更快，过大超调（积分时间=Kp/Ki）；
 *   Kd 默认关闭（测速噪声大），需要时小步试探。
 *============================================================================*/

/* ---- 可配置常量 ---- */
/* 2026-10-31已确认：CH0 -> DAC0/PC12；CH2 -> DAC2/PC10。 */
#ifndef VEL_CTRL_CH0_OUTPUT_CONFIRMED
#define VEL_CTRL_CH0_OUTPUT_CONFIRMED 1u
#endif

#define VEL_CTRL_ENC_BITS          25u        /* 双轴位置信号统一使用的控制位宽 */
#define VEL_CTRL_ENC_MODULO        (1u << VEL_CTRL_ENC_BITS)
#define VEL_CTRL_VEL_LPF_ALPHA     0.5f       /* 测速一阶低通系数 */
#ifndef VEL_CTRL_CH0_LPF_ALPHA
#define VEL_CTRL_CH0_LPF_ALPHA     VEL_CTRL_VEL_LPF_ALPHA
#endif
#ifndef VEL_CTRL_CH2_LPF_ALPHA
#define VEL_CTRL_CH2_LPF_ALPHA     VEL_CTRL_VEL_LPF_ALPHA
#endif
#ifndef VEL_CTRL_CH0_PLL_ENABLE
#define VEL_CTRL_CH0_PLL_ENABLE     0u
#endif
#ifndef VEL_CTRL_CH0_TWO_SAMPLE_ENABLE
#define VEL_CTRL_CH0_TWO_SAMPLE_ENABLE 0u
#endif
/* Cascaded projects use 10ms; the direct-position trial explicitly selects
 * 100ms in its target defines. Control still runs every 1ms in both cases. */
#ifndef VEL_CTRL_CH0_AVERAGE_ENABLE
#define VEL_CTRL_CH0_AVERAGE_ENABLE 1u /* Old experiment targets opt in by default. */
#endif
#ifndef VEL_CTRL_CH0_AVERAGE_MS
#define VEL_CTRL_CH0_AVERAGE_MS    10u
#endif
#ifndef VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
#define VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE 0u
#endif
#if VEL_CTRL_CH0_AVERAGE_MS < 1u || VEL_CTRL_CH0_AVERAGE_MS > 255u
#error VEL_CTRL_CH0_AVERAGE_MS_must_be_between_1_and_255
#endif
#if VEL_CTRL_CH0_PLL_ENABLE + VEL_CTRL_CH0_AVERAGE_ENABLE + VEL_CTRL_CH0_TWO_SAMPLE_ENABLE > 1u
#error Select_only_one_CH0_speed_estimator
#endif
#define VEL_CTRL_AVERAGE_MARKER    (-(float)VEL_CTRL_CH0_AVERAGE_MS) /* D4原alpha字段：负值绝对值为滑动窗口ms */
#ifndef VEL_CTRL_CH0_PID_CORE
#define VEL_CTRL_CH0_PID_CORE 0u
#endif
#ifndef VEL_CTRL_STABILIZATION_GYRO_FEEDBACK
#define VEL_CTRL_STABILIZATION_GYRO_FEEDBACK 0u /* Stabilization rate loop closes on the INS gyro. */
#endif
#if VEL_CTRL_STABILIZATION_GYRO_FEEDBACK && VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE
#error stabilization_gyro_feedback_replaces_the_PD_average_candidate
#endif
#if VEL_CTRL_CH0_STABILIZATION_PD_AVERAGE && (VEL_CTRL_CH0_AVERAGE_ENABLE || VEL_CTRL_CH0_PID_CORE)
#error CH0_stabilization_PD_average_requires_separate_legacy_PI_and_feedback_paths
#endif
#ifndef VEL_CTRL_CH0_D_FILTER_MS
#define VEL_CTRL_CH0_D_FILTER_MS 0u /* 0: bypass; otherwise first-order D time constant in ms. */
#endif
#ifndef VEL_CTRL_CH2_D_FILTER_MS
#define VEL_CTRL_CH2_D_FILTER_MS 0u
#endif
#if VEL_CTRL_CH0_D_FILTER_MS > 0u && VEL_CTRL_CH0_PID_CORE
#error CH0_D_filter_requires_the_legacy_PID_path
#endif
#if VEL_CTRL_CH0_TWO_SAMPLE_ENABLE && VEL_CTRL_CH0_PID_CORE
#error CH0_two_sample_feedback_requires_legacy_PID_integral_path
#endif
#ifndef VEL_CTRL_CH0_TERMINAL_RELEASE_ENABLE
#define VEL_CTRL_CH0_TERMINAL_RELEASE_ENABLE 0u
#endif
#ifndef VEL_CTRL_CH2_TERMINAL_RELEASE_ENABLE
#define VEL_CTRL_CH2_TERMINAL_RELEASE_ENABLE 0u
#endif
#ifndef VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE
#define VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE 0u
#endif
#ifndef VEL_CTRL_CH2_I_DISPLACEMENT_ENABLE
#define VEL_CTRL_CH2_I_DISPLACEMENT_ENABLE 0u
#endif
/* Correct CH0 I when using its legacy IIR feedback path. */
#define VEL_CTRL_CH0_I_DISPLACEMENT_ACTIVE \
    (VEL_CTRL_CH0_I_DISPLACEMENT_ENABLE && !VEL_CTRL_CH0_AVERAGE_ENABLE && !VEL_CTRL_CH0_PID_CORE)
#define VEL_CTRL_OUT_V_LIMIT       10.0f      /* 输出电压限幅（V，±10V 运放满量程） */
#define VEL_CTRL_REVERSE_MIN_V     0.40f      /* 正反馈保护最小驱动电压门限（V） */
#define VEL_CTRL_REVERSE_MIN_DPS   0.50f      /* 正反馈保护最小反向速度门限（°/s） */
#define VEL_CTRL_REVERSE_TRIP_MS   80u        /* 持续反向加速此时长→正反馈急停（ms） */
#define VEL_CTRL_DIR_PROBE_MAX_V   0.80f      /* 方向自检最大开环电压（V） */
#define VEL_CTRL_DIR_PROBE_MAX_MS  350u       /* 方向自检最大时长（ms） */
#define VEL_CTRL_DIR_PROBE_DEG     0.35f      /* 方向自检判定所需位移（°） */
#define VEL_CTRL_TARGET_LIMIT      2000.0f    /* 目标速度限幅（°/s） */
#define VEL_CTRL_DEF_ACC_DPS2      10.0f      /* 默认速度模式加速度（°/s²）；1ms指令增量0.01°/s */
#define VEL_CTRL_WD_FREEZE_MS      100u       /* 编码器seq冻结此时长→看门狗停机 */
/* 同步闭环轴运行中连续无效反馈拍数达到此值→反馈故障停机；1=单帧即停。
 * 被容忍的坏帧不进入闭环：保持上次DAC输出，暂停两环与轨迹状态。 */
#ifndef VEL_CTRL_BAD_FRAME_LIMIT
#define VEL_CTRL_BAD_FRAME_LIMIT   3u
#endif
#if VEL_CTRL_BAD_FRAME_LIMIT < 1u || VEL_CTRL_BAD_FRAME_LIMIT > 20u
#error VEL_CTRL_BAD_FRAME_LIMIT_must_be_between_1_and_20
#endif
#define VEL_CTRL_EN_PENDING_MS     2u         /* 使能时序：0V等2拍再置轴使能 */
#define VEL_CTRL_ENABLE_FEEDBACK_INVALID (-2) /* 同步闭环缺少可用的编码器反馈 */

#define VEL_CTRL_DEF_KP            0.001f
#define VEL_CTRL_DEF_KI            0.02f
#define VEL_CTRL_DEF_KD            0.0f
#define VEL_CTRL_I_LIMIT_DEF       10.0f     /* 默认积分限幅（V，≈不限制） */
#ifndef VEL_CTRL_CH0_BIAS_RECOVERY_VPS
#define VEL_CTRL_CH0_BIAS_RECOVERY_VPS 0.02f /* Extra unwind only, V/s. */
#endif
#ifndef VEL_CTRL_CH2_BIAS_RECOVERY_VPS
#define VEL_CTRL_CH2_BIAS_RECOVERY_VPS 0.02f
#endif

typedef struct {
    uint8_t enabled;                /* 对应轴驱动器使能状态 */
    uint8_t watchdog;               /* 1=编码器反馈故障停机 */
    uint8_t reverse_fault;          /* 1=80ms 正反馈/反推急停保护触发 */
    float   target_set;             /* 用户设定目标（°/s） */
    float   target_ramp;            /* 斜坡后的当前目标（°/s） */
    float   vel_dps;                /* 控制使用的测速值（°/s） */
    float   out_v;                  /* 当前输出电压（V） */
} VelCtrl_Status_t;

enum {
    VEL_DIR_PROBE_IDLE = 0u,
    VEL_DIR_PROBE_RUNNING = 1u,
    VEL_DIR_PROBE_MATCHED = 2u,
    VEL_DIR_PROBE_REVERSED = 3u,
    VEL_DIR_PROBE_NO_MOTION = 4u,
    VEL_DIR_PROBE_REJECTED = 5u,
    VEL_DIR_PROBE_ABORTED = 6u
};

typedef struct {
    uint8_t  state;
    uint8_t  completed_flag;
    uint16_t elapsed_ms;
    uint16_t request_id;
    float    delta_deg;
    float    peak_v;
} VelCtrl_DirProbe_t;

void VelCtrl_Init(void);            /* 主循环初始化（FPGA_IO_Init之后） */
void VelCtrl_1msIsr(void);          /* 仅1ms中断上下文，FPGA服务之后调用 */
int  VelCtrl_SetTarget(float dps);  /* CH2目标速度（带斜坡） */
void VelCtrl_SetTargetFast(float dps);  /* 设定目标速度（无斜坡直达，位置环用） */
int VelCtrl_SetAcceleration(float dps2); /* 速度模式加速度；不改变位置规划参数。 */
int  VelCtrl_SetPid(float kp, float ki, float kd);  /* 在线改PID */
void VelCtrl_ResetIntegrator(void); /* 清积分与D记忆（位置环旁路期防残甩） */
void VelCtrl_SetILimit(float lim_v);/* 积分输出限幅（V）：位置终段收紧用，
                                     * 消除换向时积分拖尾导致的极限环 */
void VelCtrl_SetOutputHold(uint8_t hold);   /* 1=屏蔽内环输出路径（不积分、
                                     * 不写DAC，位置微步直写DAC时使用；0=正常） */
int  VelCtrl_Enable(uint8_t en);    /* 1=使能（0V等2拍→PC10置高）0=停机 */
void VelCtrl_GetStatus(VelCtrl_Status_t *st);

/* Axis APIs: axis=0 (azimuth) or 2 (roll); CH1 is unsupported.
 * Invalid axes: setters return -1 / void setters do nothing;
 * status/statistics getters return a zero snapshot.
 * Existing APIs above remain fixed CH2 compatibility wrappers. */
void VelCtrl_InitAxis(uint8_t axis);
void VelCtrl_1msIsrAxis(uint8_t axis);
/* 在速度环前检查本拍反馈能否用于控制。未启用同步的轴沿用原行为。 */
uint8_t VelCtrl_FeedbackFreshAxis(uint8_t axis);
/* 在速度环后查询本拍是否保持了上次DAC输出，位置环应暂停更新。 */
uint8_t VelCtrl_FeedbackHeldAxis(uint8_t axis);
/* 在速度环后查询本拍有效测速跨越的时间（ms）。0表示未计算新速度。 */
uint16_t VelCtrl_FeedbackSpanMsAxis(uint8_t axis);
/* 仅控制ISR：锁存故障、撤使能并写安全DAC码。 */
void VelCtrl_StopFaultAxis(uint8_t axis);
/* 仅控制ISR：置零或换向后清除已停机轴的控制状态，保留物理测速历史。 */
void VelCtrl_RebaseFeedbackAxis(uint8_t axis);
void VelCtrl_SetOutputHoldAxis(uint8_t axis, uint8_t hold);
/* ISR-only position hold: freeze I without clearing bias, disabling DAC or P/D. */
void VelCtrl_SetIntegratorHoldAxis(uint8_t axis, uint8_t hold);
/* ISR-only terminal correction for the legacy PID core. Width is in deg/s.
 * Zero restores normal I; no integral state or output is reset by this API. */
void VelCtrl_SetIntegralDeadbandAxis(uint8_t axis, float width_dps);
/* ISR-only candidate: release I slowly inside the existing half-arcsecond band.
 * Position writer must request it anew after each terminal command. */
void VelCtrl_SetTerminalReleaseAxis(uint8_t axis, uint8_t request);
/* ISR-only terminal stall hint: -1/0/+1 position correction direction. */
void VelCtrl_SetBiasRecoveryAxis(uint8_t axis, int8_t direction);
int VelCtrl_SetTargetAxis(uint8_t axis, float dps);
/* Use a rate already limited by the stabilization controller. */
int VelCtrl_SetShapedTargetAxis(uint8_t axis, float dps);
/* ISR-only shaped target. Weight blends encoder (0) and inertial rate (1).
 * When holding an old INS sample, hold_integrator preserves the integral bias. */
int VelCtrl_SetStabilizationTargetAxis(uint8_t axis, float dps, float inertial_dps, float weight,
                                      uint8_t hold_integrator);
/* ISR-only: pass the INS rate update span in ms (0=repeated/held frame, >=1=fresh sample span)
 * so inner-loop D scales by the real gyro interval instead of encoder 1ms ticks. */
void VelCtrl_SetStabilizationRateSpanAxis(uint8_t axis, uint16_t span_ms);
void VelCtrl_SetTargetFastAxis(uint8_t axis, float dps);
int VelCtrl_SetAccelerationAxis(uint8_t axis, float dps2);
void VelCtrl_ResetIntegratorAxis(uint8_t axis);
void VelCtrl_SetILimitAxis(uint8_t axis, float lim_v);
int VelCtrl_SetPidAxis(uint8_t axis, float kp, float ki, float kd);
/* 稳台陀螺内环独立速度 PID（仅在稳台陀螺反馈生效时使用，与运动控制编码器 PID 隔离）。 */
int VelCtrl_SetStabilizationPidAxis(uint8_t axis, float kp, float ki, float kd);
void VelCtrl_GetStabilizationPidAxis(uint8_t axis, float *kp, float *ki, float *kd, uint8_t *custom);
int VelCtrl_EnableAxis(uint8_t axis, uint8_t en);
void VelCtrl_GetStatusAxis(uint8_t axis, VelCtrl_Status_t *st);
int VelCtrl_StartDirectionProbeAxis(uint8_t axis, uint16_t request_id);
void VelCtrl_AbortDirectionProbeAxis(uint8_t axis);
void VelCtrl_GetDirectionProbeAxis(uint8_t axis, VelCtrl_DirProbe_t *out);
void VelCtrl_ClearDirectionProbeCompletedAxis(uint8_t axis);

#define VEL_CTRL_DEF_JERK_DPS3 10.0f
/* Shape=0 linear; shape=1 jerk limited. Cascaded axes default to shape=1. */
typedef struct {
    /* lpf_alpha<0 is average window ms; 0 is legacy 10ms; (0,1] is IIR; >1 is PLL rad/s. */
    float kp,ki,kd,acceleration,jerk,lpf_alpha,i_limit;
    uint8_t shape,enable_pending;
} VelCtrl_Config_t;
typedef struct {
    float raw_velocity,p_term,i_candidate,d_term,unclamped,command_acceleration;
    uint16_t sample_delta; /* Effective interval used for this speed calculation (ms), or 0. */
    uint8_t bias_recovery; /* 1 only when the bounded extra unwind was applied. */
    uint8_t terminal_brake; /* Marker of the command consumed THIS PID cycle. */
    uint8_t terminal_integral; /* I-command dead zone consumed THIS PID cycle. */
    uint8_t terminal_release; /* Band-internal bounded I release consumed. */
    uint8_t terminal_unwind; /* Early opposing-command unwind consumed this cycle. */
    uint8_t displacement_integral; /* I timebase correction mode consumed. */
    uint8_t displacement_reconciled; /* Fresh sample reconciled a repeat/skip. */
    float command_used; /* Velocity command actually consumed by this PID cycle. */
} VelCtrl_Diagnostics_t;
void VelCtrl_GetConfigAxis(uint8_t axis,VelCtrl_Config_t *cfg);
void VelCtrl_GetDiagnosticsAxis(uint8_t axis,VelCtrl_Diagnostics_t *diag);
/* Publish the position writer's DA for feedback, without a second DAC write. */
void VelCtrl_PublishExternalOutputAxis(uint8_t axis,float volts);
void VelCtrl_SeedIntegratorAxis(uint8_t axis,float volts);
/* ISR-only diagnostic marker; it does not reset I or write a DAC. */
void VelCtrl_MarkTerminalBrakeAxis(uint8_t axis,uint8_t active);
int VelCtrl_SetJerkAxis(uint8_t axis,float jerk);
int VelCtrl_SetShapeAxis(uint8_t axis,uint8_t shape);

#endif /* __VEL_CTRL_H__ */
