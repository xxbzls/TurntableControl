#ifndef __VEL_CTRL_H__
#define __VEL_CTRL_H__

#include <stdint.h>

/*=============================================================================
 * 速度闭环模块（纯PID）
 *
 * 对象：DAC通道2（外圈轴驱动器±5V速度指令）+ 编码器CH2（EnDat 25位）
 * 结构：目标斜坡 → PID（Kp/Ki/Kd，clamping抗饱和）→ DAC → 驱动器 → 电机
 *       ← 编码器CH2测速（25位模差分+一阶低通）
 * 节拍：1ms，在 FPGA_IO_1msIsrService() 之后调用 VelCtrl_1msIsr()。
 *
 * 设计原则：只有一个PID，没有模式状态机/前馈/摩擦补偿。
 * 默认参数为 H743_testApp 步骤4 在同款驱动器+编码器上整定并实测的值：
 *   Kp=0.001 V/(°/s)、Ki=0.02（积分时间50ms）、Kd=0
 *   （实测5~1000°/s稳态误差≤0.15%，阶跃零超调），可用 $set,PIDV 在线改。
 *
 * 调参口径：
 *   Kp 加大 → 反应快、抗扰强，过大振荡（每0.001即误差100°/s出0.1V）；
 *   Ki 加大 → 消稳态差更快，过大超调（积分时间=Kp/Ki）；
 *   Kd 默认关闭（测速噪声大），需要时小步试探。
 *============================================================================*/

/* ---- 可配置常量 ---- */
#define VEL_CTRL_ENC_BITS          25u        /* CH2 EnDat 25位 */
#define VEL_CTRL_ENC_MODULO        (1u << VEL_CTRL_ENC_BITS)
#define VEL_CTRL_VEL_LPF_ALPHA     0.5f       /* 测速一阶低通系数 */
#define VEL_CTRL_OUT_V_LIMIT       5.0f       /* 输出电压限幅（V） */
#define VEL_CTRL_TARGET_LIMIT      2000.0f    /* 目标速度限幅（°/s） */
#define VEL_CTRL_TARGET_ACC        1.0f       /* 目标斜坡：每ms最大变化1°/s
                                              * （=1000°/s²，编译期常量） */
#define VEL_CTRL_WD_FREEZE_MS      100u       /* 编码器seq冻结此时长→看门狗停机 */
#define VEL_CTRL_EN_PENDING_MS     2u         /* 使能时序：0V等2拍再置PC10 */

#define VEL_CTRL_DEF_KP            0.001f
#define VEL_CTRL_DEF_KI            0.02f
#define VEL_CTRL_DEF_KD            0.0f
#define VEL_CTRL_I_LIMIT_DEF       5.0f      /* 默认积分限幅（V，≈不限制） */

typedef struct {
    uint8_t enabled;                /* 驱动器使能状态（PC10） */
    uint8_t watchdog;               /* 1=曾因编码器冻结触发看门狗停机 */
    float   target_set;             /* 用户设定目标（°/s） */
    float   target_ramp;            /* 斜坡后的当前目标（°/s） */
    float   vel_dps;                /* 滤波后实际速度（°/s） */
    float   out_v;                  /* 当前输出电压（V） */
} VelCtrl_Status_t;

void VelCtrl_Init(void);            /* 主循环初始化（FPGA_IO_Init之后） */
void VelCtrl_1msIsr(void);          /* 仅1ms中断上下文，FPGA服务之后调用 */
int  VelCtrl_SetTarget(float dps);  /* 设定目标速度（±VEL_CTRL_TARGET_LIMIT，带斜坡） */
void VelCtrl_SetTargetFast(float dps);  /* 设定目标速度（无斜坡直达，位置环用） */
int  VelCtrl_SetPid(float kp, float ki, float kd);  /* 在线改PID */
void VelCtrl_ResetIntegrator(void); /* 清积分与D记忆（位置环旁路期防残甩） */
void VelCtrl_SetILimit(float lim_v);/* 积分输出限幅（V）：位置终段收紧用，
                                     * 消除换向时积分拖尾导致的极限环 */
void VelCtrl_SetOutputHold(uint8_t hold);   /* 1=屏蔽内环输出路径（不积分、
                                     * 不写DAC，位置微步直写DAC时使用；0=正常） */
int  VelCtrl_Enable(uint8_t en);    /* 1=使能（0V等2拍→PC10置高）0=停机 */
void VelCtrl_GetStatus(VelCtrl_Status_t *st);

#endif /* __VEL_CTRL_H__ */
