#ifndef __POS_CTRL_H__
#define __POS_CTRL_H__

#include <stdint.h>
#include "../fpga_io/fpga_io.h"
#include "pos_direct.h"
#include "pos_terminal.h"

/*=============================================================================
 * 位置闭环：运动规划 -> 位置跟踪修正 -> 速度PID -> 对应轴DAC。
 * CH0默认七段恒jerk S曲线参考；CH2由POS_CTRL_CH2_SCURVE_CASCADE_ENABLE选择。
 * 对象：CH0方位轴/CH2横滚轴，各自独立规划、jerk、微步和到位统计。
 * 两轴采样配置为18位BiSS-C，控制使用25位单圈坐标；1ms更新规划位置/规划速度。
 * 无Axis后缀接口固定操作CH2。
 * 速度指令 = 规划速度 + Kp×规划位置误差 - Kd×(实际速度-规划速度)。
 * Ki预留；Kd只阻尼相对规划速度的偏差，不再抵消正常匀速运动。
 * 输出速度指令另有PVMAX制动包络及PACC/PDEC变化率限制；速度指令变化率再由
 * PJERK限制，形成S曲线，避免加速度在段切换时突变。在线降限或请求突变
 * 时允许旧加速度按jerk收回所需的短暂超出参数限速。
 * 撤使能立即关闭轴输出。
 * PSEL更新目标；PVMAX/PACC/PDEC只更新运动参数，不改变闭环模式。
 * 运动中更改目标/参数会从当前规划位置、速度重新规划，不突然反转。
 * CH0默认全程串级，包括最终定位/保持，不切入清积分的直接电压微步。
 * 末端积分由各轴的POS_CTRL_CHx_TERMINAL_I_DEADBAND_ENABLE选择：
 * 规划结束、误差在原0.01度恢复区、给定<=0.1度/秒时，同向增强I的给定采用死区，
 * 宽度为位置Kp乘本轴末端控制窗口的一半；完整位置P及I的实际速度反馈保持有效。
 * 反向纠偏及测速积分仍有效。两轴到位均按±1个编码器原始计数、持续50ms判定。
 * 微小末端指令已反向而I仍保留行程方向时，提前沿用原0.02V/s有界退回；
 * 不等到误差退出内带并判定停滞后才开始，不增加速率，不翻转积分符号。
 * 候选关闭时保留旧HOLD冻结方式及HOLD_WARMUP_MS对照开关。
 * CH2启用S曲线串级后使用相同的末端积分和20ms净位移确认算法。制动请求仍经过
 * 加速度和jerk约束，DAC全程由速度环写入；关闭时保留原末端微步。
 * POS_CTRL_CH0_MICRO_ENABLE=1可编译回退CH0微步。
 * CH0末端制动候选由POS_CTRL_CH0_TERMINAL_BRAKE_ENABLE选择：仅参考结束、
 * 误差<=原末端恢复带0.01°，实际/给定速度均<=原低速门限0.1°/s时，
 * 已有位置反馈要求的更强制动可绕过第二次jerk整形；主参考仍为S曲线。
 * 该纠偏速度不再保证全程满足规划jerk；它不会额外增加PID增益、清除I
 * 或切换DAC写者。需要制动时解除I冻结，给定整形状态同步到实际发送值。
 *=============================================================================*/

/* ---- 可配置常量 ---- */
#ifndef POS_CTRL_CH0_SCURVE
#define POS_CTRL_CH0_SCURVE        1u /* 0=CH0回退原梯形参考；CH2不受影响 */
#endif
#ifndef POS_CTRL_CH2_SCURVE_CASCADE_ENABLE
#define POS_CTRL_CH2_SCURVE_CASCADE_ENABLE 0u /* 1: S-curve and cascaded position holding. */
#endif
#define POS_CTRL_ENC_BITS          25u        /* CH0/CH2 单圈控制坐标位数 */
#define POS_CTRL_ENC_MODULO        (1u << POS_CTRL_ENC_BITS)
#define POS_CTRL_W_LIMIT           2000.0f    /* PVMAX参数的硬上限（°/s） */
#define POS_CTRL_DEF_VMAX          10.0f      /* 默认位置运行速度上限（°/s） */
#define POS_CTRL_DEF_ACC           10.0f      /* 默认位置加速度（°/s²） */
#define POS_CTRL_DEF_DEC           10.0f      /* 默认位置减速度（°/s²） */
#define POS_CTRL_DEF_JERK          10.0f      /* 默认加加速度（°/s³） */
#define POS_CTRL_MOTION_MIN        0.001f     /* 三个运动参数均须>=此值 */
#define POS_CTRL_ACCEL_LIMIT       100000.0f  /* PACC/PDEC参数硬上限（°/s²） */
#define POS_CTRL_JERK_LIMIT        10000000.0f /* PJERK参数硬上限（°/s³） */
#define POS_CTRL_DEF_KP            5.0f       /* 规划位置跟踪修正（(°/s)/°） */
#define POS_CTRL_DEF_KI            0.0f       /* 预留（行程P环无需I） */
#define POS_CTRL_DEF_KD            15.0f      /* 相对规划速度的阻尼，PIDP在线设置 */
#ifndef POS_CTRL_MICRO_ENABLE
#define POS_CTRL_MICRO_ENABLE      1u         /* 微步总开关：1=使能，0=禁止 */
#endif
#ifndef POS_CTRL_CH0_MICRO_ENABLE
#define POS_CTRL_CH0_MICRO_ENABLE  0u /* CH0保留速度PI稳态输出，避免微步切换撤掉保持量 */
#endif
#define POS_CTRL_MICRO_ENTER       0.005f       /* 微步候选位置门限（°） */
#define POS_CTRL_MICRO_V_ENTER     0.10f      /* 微步进入速度门限（°/s）：低速后切换 */
#define POS_CTRL_MICRO_EXIT        0.10f      /* 微步区位置退出门限（°，滞回防抖） */
#define POS_CTRL_MICRO_U           0.005f     /* 微步基准电压（V）：新驱动器摩擦
                                              * (~0.003V)下≈2.4°/s滑速，实机可调 */
#define POS_CTRL_MICRO_U_MAX       0.020f     /* 微步电压上限（V，堵转自升压封顶） */
#define POS_CTRL_MICRO_U_ESC       0.0005f    /* 堵转升压/成功降压步进（V） */
#define POS_CTRL_MICRO_CAP         0.0002f    /* 单步位移上限（°）＝落点分辨率。
                                              * 必须与死区同量级，否则一个脉冲
                                              * 就跨过死区形成更大极限环 */
#define POS_CTRL_MICRO_TMAX_MS     60u        /* 单脉冲超时（ms）＝堵转判定 */
#define POS_CTRL_MICRO_REST_MS     20u        /* 脉冲间歇（ms）：刹车+再粘滞 */
#define POS_CTRL_MICRO_V_ABORT     5.0f       /* 微步失控保护阈值（°/s） */
#define POS_CTRL_MICRO_DEADBAND    0.0001f    /* 微步输出零电压死区（°）。
                                              * 受DAC量化(1LSB≈153uV)与1ms脉冲
                                              * 节拍限制，实际落点≈0.0002° */
#define POS_CTRL_ARRIVAL_TOL_DEG   (360.0 / (1u << FPGA_IO_BISS_POSITION_BITS))
#define POS_CTRL_CH0_ENC_COUNT_DEG (FPGA_IO_CH0_BISS18_NORMALIZE ? \
                                    (360.0 / (1u << FPGA_IO_BISS_POSITION_BITS)) : \
                                    (360.0 / POS_CTRL_ENC_MODULO))
#define POS_CTRL_CH2_ENC_COUNT_DEG (FPGA_IO_CH2_BISS18_NORMALIZE ? \
                                    (360.0 / (1u << FPGA_IO_BISS_POSITION_BITS)) : \
                                    (360.0 / POS_CTRL_ENC_MODULO))
#ifndef POS_CTRL_CH0_TERMINAL_WINDOW
#if FPGA_IO_CH0_BISS18_NORMALIZE
#define POS_CTRL_CH0_TERMINAL_WINDOW POS_CTRL_ARRIVAL_TOL_DEG /* 18位平台按1个原始计数匹配末端窗口 */
#else
#define POS_CTRL_CH0_TERMINAL_WINDOW (1.0f / 3600.0f) /* CH0末端制动与积分控制窗口（°） */
#endif
#endif
#ifndef POS_CTRL_CH2_TERMINAL_WINDOW
#if FPGA_IO_CH2_BISS18_NORMALIZE
#define POS_CTRL_CH2_TERMINAL_WINDOW POS_CTRL_ARRIVAL_TOL_DEG /* 18位平台按1个原始计数匹配末端窗口 */
#else
#define POS_CTRL_CH2_TERMINAL_WINDOW 0.0001f  /* CH2末端制动与积分控制窗口（°） */
#endif
#endif
#define POS_CTRL_SETTLE_MS         50u        /* 到位需持续（ms） */
#ifndef POS_CTRL_CH0_BRAKE_ENVELOPE
#define POS_CTRL_CH0_BRAKE_ENVELOPE 1u /* Predict remaining-distance braking after tracking correction. */
#endif
#ifndef POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE
#define POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE 0u /* CH0 A/B: keep the cascade active after trajectory end. */
#endif
#ifndef POS_CTRL_CH0_HOLD_ENABLE
#define POS_CTRL_CH0_HOLD_ENABLE    1u /* Inner I freeze with retained output, not DAC bypass. */
#endif
/* Legacy velocity PID core only. Each cascaded axis selects its own setting;
 * overrides whole-I freezing with an I-setpoint dead zone after reference end.
 * Width is half the axis terminal control window mapped through position Kp.
 * Arrival tolerance, full position P, velocity feedback and I state are kept. */
#ifndef POS_CTRL_CH0_TERMINAL_I_DEADBAND_ENABLE
#define POS_CTRL_CH0_TERMINAL_I_DEADBAND_ENABLE 0u
#endif
#ifndef POS_CTRL_CH2_TERMINAL_I_DEADBAND_ENABLE
#define POS_CTRL_CH2_TERMINAL_I_DEADBAND_ENABLE 0u
#endif
#ifndef VEL_CTRL_CH0_PID_CORE
#define VEL_CTRL_CH0_PID_CORE 0u
#endif
#define POS_CTRL_CH0_TERMINAL_I_DEADBAND_ACTIVE \
    (POS_CTRL_CH0_TERMINAL_I_DEADBAND_ENABLE && !VEL_CTRL_CH0_PID_CORE && \
     !POS_CTRL_CH0_CONTINUOUS_HOLD_ENABLE)
/* 0 retains the unbounded release behavior when the velocity-side switch is on.
 * A finite window is armed by a nonempty position plan and runs after plan end. */
#ifndef POS_CTRL_CH0_TERMINAL_RELEASE_WINDOW_MS
#define POS_CTRL_CH0_TERMINAL_RELEASE_WINDOW_MS 0u
#endif
#ifndef POS_CTRL_CH2_TERMINAL_RELEASE_WINDOW_MS
#define POS_CTRL_CH2_TERMINAL_RELEASE_WINDOW_MS 0u
#endif
#if POS_CTRL_CH0_TERMINAL_RELEASE_WINDOW_MS > 65535u
#error POS_CTRL_CH0_TERMINAL_RELEASE_WINDOW_MS exceeds uint16_t
#endif
#if POS_CTRL_CH2_TERMINAL_RELEASE_WINDOW_MS > 65535u
#error POS_CTRL_CH2_TERMINAL_RELEASE_WINDOW_MS exceeds uint16_t
#endif
#define POS_CTRL_CH0_HOLD_ENTER     (0.5 * POS_CTRL_CH0_TERMINAL_WINDOW)
#define POS_CTRL_CH0_HOLD_EXIT      (0.75 * POS_CTRL_CH0_TERMINAL_WINDOW)
#ifndef POS_CTRL_CH0_HOLD_MS
#define POS_CTRL_CH0_HOLD_MS        50u
#endif
#ifndef POS_CTRL_CH0_HOLD_V_ENTER
#define POS_CTRL_CH0_HOLD_V_ENTER   0.05f
#endif
#ifndef POS_CTRL_CH0_HOLD_WARMUP_MS
#define POS_CTRL_CH0_HOLD_WARMUP_MS 0u /* Previous 8000ms trial failed; retain only for explicit comparisons. */
#endif
#ifndef POS_CTRL_CH0_BIAS_RECOVERY_ENABLE
#define POS_CTRL_CH0_BIAS_RECOVERY_ENABLE 1u
#endif
#ifndef POS_CTRL_CH0_RECOVERY_MS
#define POS_CTRL_CH0_RECOVERY_MS 50u
#endif
#define POS_CTRL_CH0_RECOVERY_ENTER (0.5 * POS_CTRL_CH0_TERMINAL_WINDOW)
#ifndef POS_CTRL_CH0_RECOVERY_MAX_ERROR
#define POS_CTRL_CH0_RECOVERY_MAX_ERROR 0.01
#endif
#ifndef POS_CTRL_CH0_RECOVERY_PROGRESS
#define POS_CTRL_CH0_RECOVERY_PROGRESS (2.0 * POS_CTRL_CH0_ENC_COUNT_DEG)
#endif
#ifndef POS_CTRL_CH0_RECOVERY_FILTER_ALPHA
#define POS_CTRL_CH0_RECOVERY_FILTER_ALPHA 0.0625
#endif

#ifndef POS_CTRL_CH2_HOLD_ENABLE
#define POS_CTRL_CH2_HOLD_ENABLE 1u
#endif
#ifndef POS_CTRL_CH2_HOLD_MS
#define POS_CTRL_CH2_HOLD_MS 50u
#endif
#ifndef POS_CTRL_CH2_HOLD_V_ENTER
#define POS_CTRL_CH2_HOLD_V_ENTER 0.05f
#endif
#ifndef POS_CTRL_CH2_HOLD_WARMUP_MS
#define POS_CTRL_CH2_HOLD_WARMUP_MS 0u
#endif
#ifndef POS_CTRL_CH2_BIAS_RECOVERY_ENABLE
#define POS_CTRL_CH2_BIAS_RECOVERY_ENABLE 1u
#endif
#ifndef POS_CTRL_CH2_RECOVERY_MS
#define POS_CTRL_CH2_RECOVERY_MS 50u
#endif
#ifndef POS_CTRL_CH2_RECOVERY_MAX_ERROR
#define POS_CTRL_CH2_RECOVERY_MAX_ERROR 0.01
#endif
#ifndef POS_CTRL_CH2_RECOVERY_PROGRESS
#define POS_CTRL_CH2_RECOVERY_PROGRESS (2.0 * POS_CTRL_CH2_ENC_COUNT_DEG)
#endif
#ifndef POS_CTRL_CH2_RECOVERY_FILTER_ALPHA
#define POS_CTRL_CH2_RECOVERY_FILTER_ALPHA 0.0625
#endif
#if POS_CTRL_CH0_HOLD_MS > 65535u || POS_CTRL_CH2_HOLD_MS > 65535u || \
    POS_CTRL_CH0_RECOVERY_MS > 65535u || POS_CTRL_CH2_RECOVERY_MS > 65535u
#error Position terminal hold and recovery counters must fit uint16_t.
#endif
#define POS_CTRL_TARGET_LIMIT      360.0f     /* 目标限幅（°） */
#define POS_CTRL_STAT_N            16u        /* POSSTAT残差环形深度 */

typedef struct {
    uint8_t active;                 /* 位置模式且使能 */
    uint8_t zone;                   /* 0串级 1微步 2积分保持 3位置直驱候选配置 */
    uint8_t in_position;            /* 规划结束、低速且残差在一个原始计数内持续50ms */
    float   target;                 /* 位置目标（°，=用户PSEL设定，恒定） */
    float   err;                    /* 当前误差（°，最短路径） */
    float   out_v;                  /* 当前输出电压（V） */
    float   vmax;                   /* 配置速度上限（°/s） */
    float   acc;                    /* 配置加速度（°/s²） */
    float   dec;                    /* 配置减速度（°/s²） */
    float   jerk;                   /* 配置jerk（°/s³） */
    float   ref_pos;                /* 规划位置（°，[0,360)） */
    float   ref_vel;                /* 规划速度（°/s，有符号） */
    uint8_t profile_busy;           /* 1=规划运动未结束；0不等同于实际到位 */
    float ref_acc;                 /* 规划加速度，直驱D5采样使用 */
    uint8_t direct_fault;           /* 直驱试验保护触发，显式重新使能清除 */
    uint8_t terminal_brake_enabled; /* 串级末端反馈制动启用标志 */
    uint8_t terminal_brake_active;  /* 本拍选择的制动指令；下一拍速度PID使用 */
} PosCtrl_Status_t;

typedef struct {
    uint32_t stops;                 /* 累计到位次数 */
    uint16_t count;                 /* 有效残差样本数 */
    float   last;                   /* 最近一次到位残差（°） */
    float   mean;                   /* 残差均值（系统性偏置） */
    float   min;
    float   max;
    float   range;                  /* max-min（随机散布） */
    float   sigma;                  /* 残差标准差 */
} PosCtrl_PosStat_t;

void PosCtrl_Init(void);
void PosCtrl_1msIsr(uint8_t active);    /* 仅1ms中断；active=位置模式且已使能。
                                         * 行程段经VelCtrl_SetTargetFast驱动内环；
                                         * 微步段旁路内环直写DAC2（在其后调用） */
void PosCtrl_SetTargetPos(float deg);   /* 设定位置目标（[0,360)最短路径） */
int  PosCtrl_SetPidP(float kp, float ki, float kd);   /* 跟踪P/预留I/速度偏差阻尼D */
int  PosCtrl_SetVMax(float dps);        /* [0.001,2000]，失败返回-1且保留原值 */
int  PosCtrl_SetAcc(float dps2);        /* [0.001,100000]，失败返回-1 */
int  PosCtrl_SetDec(float dps2);        /* [0.001,100000]，失败返回-1 */
int  PosCtrl_SetJerk(float dps3);       /* [0.001,10000000]，失败返回-1 */
void PosCtrl_GetStatus(PosCtrl_Status_t *st);
void PosCtrl_GetPosStat(PosCtrl_PosStat_t *st);
void PosCtrl_ResetPosStat(void);

/* Axis APIs: axis=0 (azimuth) or 2 (roll); CH1 is unsupported.
 * Invalid axes: setters return -1 / void setters do nothing;
 * status/statistics getters return a zero snapshot.
 * Existing APIs above remain fixed CH2 compatibility wrappers. */
void PosCtrl_InitAxis(uint8_t axis);
void PosCtrl_1msIsrAxis(uint8_t axis, uint8_t active);
/* 仅控制ISR：置零或换向后将已停机轴的目标和规划参考对齐到当前位置。 */
void PosCtrl_RebaseFeedbackAxis(uint8_t axis);
void PosCtrl_SetTargetPosAxis(uint8_t axis, float deg);
int PosCtrl_SetPidPAxis(uint8_t axis, float kp, float ki, float kd);
int PosCtrl_SetVMaxAxis(uint8_t axis, float dps);
int PosCtrl_SetAccAxis(uint8_t axis, float dps2);
int PosCtrl_SetDecAxis(uint8_t axis, float dps2);
int PosCtrl_SetJerkAxis(uint8_t axis, float dps3);
void PosCtrl_GetStatusAxis(uint8_t axis, PosCtrl_Status_t *st);
void PosCtrl_GetPosStatAxis(uint8_t axis, PosCtrl_PosStat_t *st);
void PosCtrl_ResetPosStatAxis(uint8_t axis);

void PosCtrl_GetPidAxis(uint8_t axis,float pid[3]);

/* Experimental CH0 direct-position target only. Protocol selector3 uses V-based
 * independent gains; selector1 and the existing Flash bank remain legacy units. */
uint8_t PosCtrl_DirectAxis(uint8_t axis);
void PosCtrl_PrepareOutputAxis(uint8_t axis,uint8_t position_mode);
int PosCtrl_SetDirectPidAxis(uint8_t axis,float kp,float ki,float kd);
void PosCtrl_GetDirectDiagnosticsAxis(uint8_t axis,PosDirect_State *state);
void PosCtrl_ClearDirectFaultAxis(uint8_t axis);

#endif /* __POS_CTRL_H__ */
