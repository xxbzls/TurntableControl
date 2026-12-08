#ifndef __FPGA_IO_H__
#define __FPGA_IO_H__

/*=============================================================================
 * FPGA数据交互模块（唯一对外接口）
 *
 * 通过FMC总线与FPGA交互的独立模块，主程序只使用本头文件的函数接口：
 *   1) DIN ：实时读取FPGA外部6路输入IO电平（1ms缓存）；
 *   2) DOUT：按需设置FPGA外部6路输出IO电平（软件影子+整字原子写）；
 *   3) DAC ：按需实时设置3路DAC输出码值（影子值，1ms刷新边界生效）；
 *   4) ENC ：定时1ms读取三路编码器最新值，按配置触发下一帧。
 *
 * 使用方法（2026-10-03起，全部FMC访问归拢到1ms中断）：
 *   - 上电调用一次FPGA_IO_Init()（内部完成就绪等待、身份校验与四类功能
 *     初始化；此时TIM1中断尚未启动，天然独占FMC）；
 *   - TIM1 1ms中断内调用一次FPGA_IO_1msIsrService()：运行期全部FMC读写
 *     集中于此（编码器快照/DIN/GLOBAL_ERROR/DOUT安全态监视/低频回读/
 *     写请求执行），典型6~7次、最坏约22次访问（20~30us）；
 *   - 主循环读数据一律调用Get类接口（读ISR刷新的缓存，零FMC成本）；
 *   - 主循环写（DAC_Set/DOUT_Set/DOUT_Enable）为请求语义：提交后由ISR
 *     在1ms节拍内代为执行，DAC实际输出经FPGA刷新边界，合计延迟≤2ms。
 *
 * 约束：主循环禁止直接访问FPGA寄存器；FPGA_IO_1msIsrService()仅允许在
 * TIM1 1ms中断内调用（禁止在主循环或其他中断调用，避免双上下文FMC并发）；
 * FPGA_IO_ENC_Config()直接访问FMC，仅允许在Init流程内使用，运行期禁止。
 * 移植说明：本头文件不依赖任何MCU头文件；换平台只需改fpga_io.c内部的
 * 寄存器访问宏（fpga_fmc_regmap.h）与HAL_GetTick/HAL_Delay/__DSB三个原语。
 *============================================================================*/

#include <stdint.h>

#ifndef FPGA_IO_CH0_SYNC_DIAG
#define FPGA_IO_CH0_SYNC_DIAG 0
#endif

/* Allow the existing actuator paths during the synchronized-sampling trial. */
#ifndef FPGA_IO_CH0_SYNC_CLOSED_LOOP
#define FPGA_IO_CH0_SYNC_CLOSED_LOOP 0
#endif

#if FPGA_IO_CH0_SYNC_CLOSED_LOOP && !FPGA_IO_CH0_SYNC_DIAG
#error FPGA_IO_CH0_SYNC_CLOSED_LOOP requires FPGA_IO_CH0_SYNC_DIAG
#endif

#define FPGA_IO_CH0_SYNC_DIAG_ONLY (FPGA_IO_CH0_SYNC_DIAG && !FPGA_IO_CH0_SYNC_CLOSED_LOOP)

/* Read CH2's completed transaction and start its next one in the TIM1 ISR. */
#ifndef FPGA_IO_CH2_SYNC_CLOSED_LOOP
#define FPGA_IO_CH2_SYNC_CLOSED_LOOP 0u
#endif

/* Raw 25-bit CH2 count at mechanical zero. Other targets use encoder zero by default. */
#ifndef FPGA_IO_CH2_ZERO_COUNT
#define FPGA_IO_CH2_ZERO_COUNT 0u
#endif
#if FPGA_IO_CH2_ZERO_COUNT >= (1u << 25)
#error FPGA_IO_CH2_ZERO_COUNT must fit the 25-bit CH2 single-turn counter
#endif
#ifndef FPGA_IO_CH2_REVERSE_COORDINATE
#define FPGA_IO_CH2_REVERSE_COORDINATE 0u
#endif
#ifndef FPGA_IO_CH2_REVERSE_DAC
#define FPGA_IO_CH2_REVERSE_DAC FPGA_IO_CH2_REVERSE_COORDINATE
#endif

#define FPGA_IO_ENC_CONTROL_POSITION_MASK ((1u << 25) - 1u)
#define FPGA_IO_BISS_POSITION_BITS 18u
#define FPGA_IO_BISS_POSITION_MASK ((1u << FPGA_IO_BISS_POSITION_BITS) - 1u)
#define FPGA_IO_BISS_TO_CONTROL_SHIFT (25u - FPGA_IO_BISS_POSITION_BITS)

#ifndef FPGA_IO_CH0_BISS18_NORMALIZE
#define FPGA_IO_CH0_BISS18_NORMALIZE 0u
#endif
#ifndef FPGA_IO_CH2_BISS18_NORMALIZE
#define FPGA_IO_CH2_BISS18_NORMALIZE 0u /* 1: FPGA publishes a right-aligned native BiSS-C count. */
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Convert control voltage to physical DA voltage, with 0 V unchanged. */
float FPGA_IO_DAC_Voltage(uint8_t ch, float control_voltage);

/* CH0/CH2 only. Directions: 1=positive, 2=negative; measurement=0 for DA, 1 for encoder.
 * Read returns 0 for an unsupported axis/selector. The setter returns 1 on success,
 * including a no-op, and 0 on rejection. Set only in TIM1 with the axis stopped and
 * disabled. Both directions must have the same parity of changes from build defaults. */
uint8_t FPGA_IO_DirectionAxis(uint8_t axis, uint8_t measurement);
uint8_t FPGA_IO_SetDirectionAxis(uint8_t axis, uint8_t measurement, uint8_t direction);
uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t axis);

#if FPGA_IO_CH0_SYNC_DIAG || FPGA_IO_CH2_SYNC_CLOSED_LOOP
typedef struct {
    uint32_t ticks;
    uint32_t no_new_sample_ticks;
    uint32_t sequence_gap_ticks;
} FPGA_IO_EncoderSyncDiag_t;

/* Keil Watch counters. The first valid frame establishes the sequence baseline. */
#if FPGA_IO_CH0_SYNC_DIAG
typedef FPGA_IO_EncoderSyncDiag_t FPGA_IO_Ch0SyncDiag_t;
extern volatile FPGA_IO_Ch0SyncDiag_t fpga_ch0_sync_diag;
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
extern volatile FPGA_IO_EncoderSyncDiag_t fpga_ch2_sync_diag;
#endif
#endif

/* FPGA_IO_Init返回值：0=全部成功；否则对应阶段bit置位 */
#define FPGA_IO_ERR_GLOBAL   0x01u  /* 就绪等待/身份版本校验失败 */
#define FPGA_IO_ERR_DOUT     0x02u  /* DOUT安全序列初始化失败 */
#define FPGA_IO_ERR_DIN      0x04u  /* DIN配置失败 */
#define FPGA_IO_ERR_DAC      0x08u  /* DAC初始化失败（含配置错/安全码回读不符） */
#define FPGA_IO_ERR_ENC      0x10u  /* 编码器配置失败（含配置非法锁存） */

/* 编码器协议（FPGA_ENC_PROTOCOL 同值） */
#define FPGA_IO_ENC_PROTOCOL_BISSC    0x01u  /* BiSS-C */
#define FPGA_IO_ENC_PROTOCOL_ENDAT22  0x03u  /* EnDat 2.2 */

/* 编码器通道数据缓存（FPGA_IO_1msService自动更新）。
 * 新数据唯一判据：sample_seq变化；status为FPGA STATUS寄存器原值
 * （bit0/bit1历史有效标志，bit3最近一帧有效，bit4 CRC错，bit9配置错…）。 */
typedef struct {
    uint32_t position;      /* 单圈位置计数（工程标定后，再扣除本次运行的机械零位） */
    uint32_t multiturn;     /* 多圈值（当前FPGA单圈模式下恒为0） */
    uint16_t sample_seq;    /* 有效帧序号，每帧+1回绕 */
    uint16_t status;        /* STATUS寄存器原值 */
    uint16_t proto_status;  /* bit3:0协议号、bit9:4位置位数 */
    uint16_t error_count;   /* 错误帧计数（0xFFFF饱和） */
    uint16_t window_seq;    /* 本批数据来自0x90窗口的哪个发布序号（15位） */
    uint8_t  new_sample;    /* 1=该路自身sample_seq变化且尚未被FPGA_IO_ENC_Data()读取 */
    uint8_t  online;        /* 历史有效状态位；CH0/CH2在故障后由下一笔新有效帧恢复 */
    uint8_t  direction_reversed; /* 1=本次运行的测角方向相对出厂标定反向 */
    uint32_t mechanical_zero; /* 本次运行的零位在当前测角方向中的计数 */
} FPGA_IO_Enc_t;

/* 单圈位置的换向变换，可在工程标定和当前测角坐标之间双向转换。 */
static inline uint32_t FPGA_IO_ENC_OrientCount(const FPGA_IO_Enc_t *sample, uint32_t position)
{
    return sample->direction_reversed ? (0u - position) & FPGA_IO_ENC_CONTROL_POSITION_MASK : position;
}

/* 工程标定坐标，用于测速历史和按物理角度标定的补偿。 */
static inline uint32_t FPGA_IO_ENC_BasePosition(const FPGA_IO_Enc_t *sample)
{
    const uint32_t position = sample->mechanical_zero == 0u ? sample->position :
        (sample->position + sample->mechanical_zero) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
    return FPGA_IO_ENC_OrientCount(sample, position);
}

static inline int FPGA_IO_ENC_StatusValid(uint16_t status)
{
    const uint16_t good = (1u << 0) | (1u << 1) | (1u << 3);
    const uint16_t errors = (1u << 4) | (1u << 9);
    return (status & (good | errors)) == good;
}

static inline int FPGA_IO_ENC_FeedbackValid(const FPGA_IO_Enc_t *sample)
{
    return sample != 0 && sample->online && FPGA_IO_ENC_StatusValid(sample->status);
}

/* 由TIM1中断同步触发采样并用于闭环的轴：每个控制拍都要求反馈有效，
 * 不能只靠sample_seq冻结看门狗。 */
static inline int FPGA_IO_ENC_SyncClosedLoop(uint8_t ch)
{
    return (ch == 0u && FPGA_IO_CH0_SYNC_CLOSED_LOOP) ||
           (ch == 2u && FPGA_IO_CH2_SYNC_CLOSED_LOOP);
}

/* GLOBAL_ERROR中命中此掩码的位视为运行期故障：两轴停机并禁止使能。 */
#ifndef FPGA_IO_GLOBAL_ERROR_STOP_MASK
#define FPGA_IO_GLOBAL_ERROR_STOP_MASK 0xFFFFu
#endif
#define FPGA_IO_FAULT_GLOBAL_ERROR (1u << 0)
#define FPGA_IO_FAULT_DOUT_STATUS  (1u << 1)
/* 输出联锁在每个1ms控制拍开始检查，触发后保持安全输出，重新上电初始化才解锁。 */
uint8_t FPGA_IO_Fault(void);
uint8_t FPGA_IO_FaultReason(void); /* 已锁存的 FPGA_IO_FAULT_xxx 按位或 */

/*---------------------------------------------------------------------------
 * 初始化与周期服务
 *---------------------------------------------------------------------------*/
/* 上电调用一次：就绪等待(500ms超时)→身份/版本校验→DOUT→DIN→DAC→ENC初始化。
 * 返回0=全部成功；否则为FPGA_IO_ERR_xxx按位或，失败的功能保持安全态。 */
int      FPGA_IO_Init(void);
/* Latched FPGA_IO_ERR_xxx mask; failures inhibit periodic FMC writes and DAC output. */
uint8_t  FPGA_IO_InitErrors(void);

/* 仅TIM1 1ms中断内调用：检查DOUT/GLOBAL_ERROR联锁，再执行写请求，
 * 更新编码器、DIN和实际输出回读缓存。全程非阻塞。 */
void     FPGA_IO_1msIsrService(void);

typedef struct {
    uint8_t din_filtered;  /* 滤波后的输入电平，bit5:0 为 DIN5:0。 */
    uint8_t din_active;    /* 已按极性归一的输入状态，1=有效。 */
    uint8_t dout_applied;  /* FPGA 实际生效的输出电平，bit5:0 为 DOUT5:0。 */
    uint8_t valid;         /* 1=已完成一拍采集。 */
} FPGA_IO_DigitalSnapshot_t;

/* 同一拍的数字量缓存，仅从内存读取。初始化失败或采集前返回无效零值。 */
void     FPGA_IO_GetDigitalSnapshot(FPGA_IO_DigitalSnapshot_t *out);

/*---------------------------------------------------------------------------
 * 1) DIN：6路输入（1ms缓存）
 *---------------------------------------------------------------------------*/
/* 有效电平bit5:0（已按极性掩码归一，1=该路有效） */
uint8_t  FPGA_IO_DIN_Level(void);
/* 取走并清除上升沿/下降沿事件缓存（bit5:0粘滞事件合并，读后清零；
 * 内部短临界区与ISR累积互斥，可在主循环安全调用） */
uint8_t  FPGA_IO_DIN_TakeRising(void);
uint8_t  FPGA_IO_DIN_TakeFalling(void);

/*---------------------------------------------------------------------------
 * 2) DOUT：6路输出（低有效硬件，物理1=负载不动作）
 *---------------------------------------------------------------------------*/
/* 按掩码设置目标电平（请求语义）：提交后ISR在1ms节拍内代写FPGA影子。
 * FPGA初始化失败或输出联锁锁存时忽略请求。 */
void     FPGA_IO_DOUT_Set(uint8_t mask, uint8_t value);
/* 软件影子值（ISR侧维护的目标电平缓存） */
uint8_t  FPGA_IO_DOUT_GetShadow(void);
/* 回读FPGA实际输出电平（1ms缓存，bit5:0） */
uint8_t  FPGA_IO_DOUT_GetApplied(void);
/* 总使能开关（请求语义）：1=目标值生效；0=硬件回安全值0x3F。
 * 主动关闭是正常状态，不能通过此接口解锁输出联锁。 */
void     FPGA_IO_DOUT_Enable(uint8_t enable);
/* FPGA DOUT安全态实际回读（1ms缓存），总使能关闭时正常为1。 */
uint8_t  FPGA_IO_DOUT_SafeActive(void);

/*---------------------------------------------------------------------------
 * 3) DAC：3路输出（写影子值，≤1ms自动刷新边界生效）
 *---------------------------------------------------------------------------*/
/* 设置某路输出码值（请求语义）：ch=0/1/2，code为16位DAC码
 * （内部2.5V基准：0x0000=0V，0x8000=1.25V，0xFFFF=2.5V）。返回0已提交，
 * -1为参数错误或输出禁用。
 * 提交后ISR在1ms节拍内代写影子，实际输出经FPGA刷新边界，合计延迟≤2ms。 */
int      FPGA_IO_DAC_Set(uint8_t ch, uint16_t code);
/* 回读某路最近一次完整发送的码值（ISR每100ms回读的缓存） */
uint16_t FPGA_IO_DAC_GetApplied(uint8_t ch);
/* 仅1ms中断上下文调用：联锁允许时直写DAC影子，配合FPGA_IO_DAC_CommitIsr
 * 或下一个FPGA刷新边界生效。主循环禁止调用（主循环用FPGA_IO_DAC_Set）。 */
void     FPGA_IO_DAC_WriteIsr(uint8_t ch, uint16_t code);
/* 仅1ms中断上下文调用：立即提交已写入的DAC影子（bit0/1/2对应DAC0/1/2），
 * 同步发起SPI发送，消除≤1ms的异步自动刷新拍频抖动。 */
void     FPGA_IO_DAC_CommitIsr(uint8_t channel_mask);

/*---------------------------------------------------------------------------
 * 4) ENC：3路编码器（1ms服务自动更新缓存）
 *---------------------------------------------------------------------------*/
/* 读取某路数据缓存指针（ch=0/1/2），同时清除该路new_sample标志；
 * ch越界返回0。sample_seq变化=有新数据 */
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t ch);
/* 便捷取位置值（ch越界返回0） */
uint32_t FPGA_IO_ENC_Position(uint8_t ch);
/* 仅在1ms中断采样后调用。CH0/CH2有本拍新有效样本时，将当前位置在RAM中置零。
 * 返回1表示已置零，返回0保留原零位。调用方应确保该轴停机且无待执行使能。 */
uint8_t FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t ch);
/* Boot only, before the first encoder cache publication. */
uint8_t FPGA_IO_ENC_RestoreMechanicalZero(uint8_t ch,uint32_t offset);
/* 运行时重新配置某路编码器（FPGA影子+COMMIT提交，auto_enable=1时三路同步重启）。
 * ⚠️ 直接访问FMC，违反运行期"全部FMC访问仅在1ms中断"规则，仅允许在
 * FPGA_IO_Init()流程内使用，运行期禁止调用（如需运行期改配置，须扩展
 * 写请求机制）。
 * protocol取FPGA_IO_ENC_PROTOCOL_xxx；bits=位置位数(1~32)；
 * clock_div=串行时钟分频(CLK=50MHz/[2*(div+1)]，24=1MHz)；
 * period_clks=自动采集周期(单位20ns，50000=1ms，0=不自动)；
 * ACK超时按协议自动取值(BiSS-C=2000/EnDat=250)。返回0成功/-1参数错 */
int      FPGA_IO_ENC_Config(uint8_t ch, uint8_t protocol, uint8_t bits,
                            uint16_t clock_div, uint32_t period_clks,
                            uint8_t auto_enable);

/*---------------------------------------------------------------------------
 * 诊断
 *---------------------------------------------------------------------------*/
/* 1=FPGA_IO_Init全部成功 */
uint8_t  FPGA_IO_Ready(void);
/* GLOBAL_ERROR最近实际回读（1ms缓存）；故障锁存原因见FPGA_IO_FaultReason。 */
uint16_t FPGA_IO_GlobalError(void);

#ifdef __cplusplus
}
#endif

#endif /* __FPGA_IO_H__ */
