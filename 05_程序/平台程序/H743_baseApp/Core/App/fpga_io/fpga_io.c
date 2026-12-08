/*=============================================================================
 * FPGA数据交互模块实现
 *
 * 职责：封装FMC寄存器访问、影子变量、编码器快照流水线和W1C事件管理，
 * 对上仅提供fpga_io.h的函数接口。
 *
 * 运行上下文规则（2026-10-03起，全部FMC访问归拢到1ms中断）：
 *   - 运行期全部FMC读写仅在TIM1 1ms中断内执行（FPGA_IO_1msIsrService()，
 *     由应用层Function_1msIsr()调用），主循环禁止直接访问FPGA寄存器；
 *   - 主循环读数据一律读本模块维护的缓存（由1ms服务刷新）；
 *   - 主循环写（DAC/DOUT/总使能）一律通过写请求接口提交（DAC_Set等
 *     函数签名不变，内部已改为请求语义），由ISR在1ms节拍内代为执行，
 *     实际生效延迟≤1ms（DAC另有≤1ms刷新边界，合计≤2ms）；
 *   - FPGA_IO_Init()在TIM1中断启动之前执行，天然独占FMC，不受上述
 *     规则约束。
 * 初始化顺序有安全要求（依据docs/FPGA寄存器完整列表与4类功能操作手册）：
 *   全局校验 → DOUT安全序列 → DIN滤波/清沿 → DAC安全序列 → ENC配置+同步启动。
 * 四类功能在FPGA复位后均处于安全态（DOUT=0x3F、DAC=0x8000、ENC未使能），
 * 初始化的职责是按安全顺序把各功能过渡到工作态。
 *
 * 移植到其它项目只需修改本文件包含的fpga_fmc_regmap.h（寄存器访问宏），
 * 以及stm32h7xx.h提供的HAL_GetTick/HAL_Delay/__DSB三个原语。
 *============================================================================*/
#include "fpga_io.h"
#include "fpga_fmc_regmap.h"
#include "stm32h7xx.h"

#if defined(TT_FPGA_IO_HOST_TEST)
/* Host tests exercise this driver with a register model, never a real FMC bus. */
uint16_t TT_TestFPGARead(uint16_t address);
void TT_TestFPGAWrite(uint16_t address, uint16_t value);
#undef FPGA_FMC_READ
#undef FPGA_FMC_WRITE
#define FPGA_FMC_READ(address) TT_TestFPGARead((uint16_t)(address))
#define FPGA_FMC_WRITE(address, value) TT_TestFPGAWrite((uint16_t)(address), (uint16_t)(value))
#endif

/*=============================================================================
 * 内部状态
 *
 * 上下文归属：标注[ISR]的变量由1ms中断写、主循环读（8/16/32位对齐访问原子，
 * volatile禁止编译器缓存读取）；enc_cache为结构体，主循环读取存在
 * 撕裂可能，当前消费者仅每秒一次的调试读取可接受，电机闭环接入时
 * 改双缓冲发布（见docs/电机闭环控制分步实施计划_20261003.md步骤4）。
 *============================================================================*/
#define FPGA_IO_ENC_CH_COUNT   3u
#define FPGA_IO_ENC_FRAME_TIMEOUT_20NS  5000u   /* 整帧超时，单位20ns */
#define FPGA_IO_DAC_CH_COUNT   3u
#define FPGA_IO_SNAPSHOT_RETRY 4u              /* 快照序号确认的有界重试次数 */

static uint8_t  fpga_io_ready;                  /* 1=初始化全部成功（Init后不变） */
static uint8_t  fpga_io_init_errors = FPGA_IO_ERR_GLOBAL;
static volatile uint8_t fpga_io_fault_reason;    /* [ISR] 运行期输出联锁，初始化后只置位 */
static volatile uint16_t fpga_io_global_error;  /* [ISR] GLOBAL_ERROR缓存(1ms刷新) */

/* DOUT软件影子：[ISR]所有（写请求在ISR内合成并整字写FMC），主循环只读 */
static volatile uint8_t dout_shadow;

/* DIN缓存：[ISR]电平为最新值；边沿为"至少发生过一次"合并语义，
 * ISR内累积(|=)，主循环Take接口用短临界区原子取走清零 */
static volatile uint8_t din_level_cache;
static volatile uint8_t din_rising_cache;
static volatile uint8_t din_falling_cache;

/* ENC缓存与快照流水状态：[ISR]写、主循环读 */
static FPGA_IO_Enc_t enc_cache[FPGA_IO_ENC_CH_COUNT];
static volatile uint8_t dac_direction_flips; /* 每路相对工程标定DA方向的反向位。 */
static uint16_t enc_last_snapshot_seq;
/* 每路最近一次已搬入缓存的sample_seq：仅当该路序号变化时才置new_sample
 * （0x90窗口是"任一路更新即整包发布"，其余两路只是被重读，不是新样本）。 */
static uint16_t enc_pub_seq[FPGA_IO_ENC_CH_COUNT];
/* 闭环轴(CH0/CH2)是否已发布过有效样本；CH1仅监视，不使用。 */
static uint8_t enc_has_sample[FPGA_IO_ENC_CH_COUNT];
/* 当前1ms采样服务已发布有效新样本的闭环通道，不随读取缓存而清除。 */
static uint8_t enc_fresh_mask;

#if FPGA_IO_CH0_SYNC_DIAG || FPGA_IO_CH2_SYNC_CLOSED_LOOP
typedef struct {
    uint16_t sequence;
    uint8_t ready;
} EncoderSyncSequence;

#if FPGA_IO_CH0_SYNC_DIAG
volatile FPGA_IO_Ch0SyncDiag_t fpga_ch0_sync_diag;
static EncoderSyncSequence ch0_sync_sequence;
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
volatile FPGA_IO_EncoderSyncDiag_t fpga_ch2_sync_diag;
static EncoderSyncSequence ch2_sync_sequence;
#endif

static void fpga_io_enc_start_synchronized(void)
{
#if FPGA_IO_CH0_SYNC_DIAG
    FPGA_FMC_WRITE(FPGA_REG_ENC0_CONTROL, FPGA_ENC_CONTROL_START_ONCE);
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    FPGA_FMC_WRITE(FPGA_REG_ENC0_CONTROL + 2u * FPGA_REG_ENC_CHANNEL_STRIDE,
                   FPGA_ENC_CONTROL_START_ONCE);
#endif
    __DSB();
}

static void fpga_io_enc_sync_diag_tick(volatile FPGA_IO_EncoderSyncDiag_t *diag,
                                       EncoderSyncSequence *state,
                                       uint16_t sequence, int valid)
{
    diag->ticks++;
    if (!valid || (state->ready && sequence == state->sequence)) {
        diag->no_new_sample_ticks++;
        return;
    }
    if (state->ready && (uint16_t)(sequence - state->sequence) != 1u) {
        diag->sequence_gap_ticks++;
    }
    state->sequence = sequence;
    state->ready = 1u;
}
#endif

/* [ISR]回读缓存：数字量及DOUT安全态(1ms)、DAC实际生效值(100ms)。 */
/* 用一次对齐的32位读写发布三个电平字节及有效位。 */
static volatile uint32_t digital_snapshot_cache;
static volatile uint8_t  dout_status_cache;
static volatile uint16_t dac_applied_cache[FPGA_IO_DAC_CH_COUNT];
static uint8_t dout_expected_enabled;  /* [ISR] 上一拍设置的DOUT总使能，含主动关闭 */

/* 主循环→ISR写请求槽（单生产者单消费者）：主循环填参数后置flag，
 * ISR每周期检查、代为执行、清flag。数据先写、flag后置（__DMB保序）；
 * 同类型同拍多个请求时最后一次覆盖，对手动/命令级写场景足够。 */
static volatile uint8_t  req_dac_flag;          /* 每位对应一路待写DAC */
static volatile uint16_t req_dac_code[FPGA_IO_DAC_CH_COUNT];
static volatile uint8_t  req_dout_flag;         /* 1=有DOUT写请求 */
static volatile uint8_t  req_dout_mask;
static volatile uint8_t  req_dout_value;
static volatile uint8_t  req_dout_en_flag;      /* 1=有DOUT总使能请求 */
static volatile uint8_t  req_dout_en;

/* CH0/CH2由各自控制器专写，周期服务仅保持未接入控制的CH1为安全码。 */

static uint16_t service_cycle;                  /* 1ms服务周期计数 */

/* 当前平台编码器上电配置：三路 BiSS-C，18 位，分频 24。
 * 各字段含义：
 *   protocol   : 协议号，写入配置区B+0的bit3:0（1=BiSS-C，3=EnDat2.2）
 *   bits       : 位置位数，写入B+0的bit9:4
 *   clock_div  : 串行时钟分频，写入B+1。CLK=50MHz/[2*(div+1)]，div=24→1MHz
 *   period_clks: 自动采集周期，写入B+2/B+3（低字在前），单位20ns。50000*20ns=1ms，
 *                三路共用一个公共触发计数器，周期必须一致才能同拍启动
 *   ack_timeout: 帧头(ACK)等待超时，写入B+4，单位50MHz时钟周期(20ns)。
 *                BiSS-C的ACK/START阶段在1MHz MA下会跨多个时钟，250(5us)窗口实测
 *                会导致约5个MA脉冲后提前停止，因此取2000(40us)；EnDat 250(5us)足够
 */
typedef struct {
    uint8_t  protocol;      /* 协议号：FPGA_ENC_PROTOCOL_BISSC / ENDAT22 */
    uint8_t  bits;          /* 编码器有效位置位数 */
    uint16_t clock_div;     /* 串行时钟分频，24=1MHz */
    uint32_t period_clks;   /* 自动采集周期(20ns单位)，50000=1ms */
    uint16_t ack_timeout;   /* ACK帧头超时(20ns单位) */
} enc_default_cfg_t;

static const enc_default_cfg_t enc_default_cfg[FPGA_IO_ENC_CH_COUNT] = {
    { FPGA_ENC_PROTOCOL_BISSC, FPGA_IO_BISS_POSITION_BITS, 24u, 50000u, 2000u }, /* CH0 方位 */
    { FPGA_ENC_PROTOCOL_BISSC, FPGA_IO_BISS_POSITION_BITS, 24u, 50000u, 2000u }, /* CH1 中框 */
    { FPGA_ENC_PROTOCOL_BISSC, FPGA_IO_BISS_POSITION_BITS, 24u, 50000u, 2000u }, /* CH2 横滚 */
};

/*=============================================================================
 * 初始化
 *============================================================================*/
/* 轮询等待FPGA寄存器从机就绪，超时返回0。 */
static uint8_t fpga_io_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while ((HAL_GetTick() - start) < timeout_ms) {
        if (FPGA_FMC_READ(FPGA_REG_DEVICE_ID) == FPGA_DEVICE_ID_VALUE &&
            (FPGA_FMC_READ(FPGA_REG_GLOBAL_STATUS) & FPGA_GLOBAL_STATUS_READY) != 0u) {
            return 1u;
        }
        HAL_Delay(10);
    }
    return 0u;
}

static uint8_t fpga_io_read_global_fault(void)
{
    fpga_io_global_error = FPGA_FMC_READ(FPGA_REG_GLOBAL_ERROR);
    return (fpga_io_global_error & FPGA_IO_GLOBAL_ERROR_STOP_MASK) != 0u
        ? FPGA_IO_FAULT_GLOBAL_ERROR : 0u;
}

static uint8_t fpga_io_check_output_status(void)
{
    const uint8_t expected = dout_expected_enabled ? FPGA_DOUT_STATUS_GLOBAL_ENABLE
                                                   : FPGA_DOUT_STATUS_SAFE_ACTIVE;
    uint8_t reason = fpga_io_read_global_fault();
    dout_status_cache = (uint8_t)(FPGA_FMC_READ(FPGA_REG_DOUT_STATUS) &
        (FPGA_DOUT_STATUS_GLOBAL_ENABLE | FPGA_DOUT_STATUS_ERROR_ACTIVE | FPGA_DOUT_STATUS_SAFE_ACTIVE));
    if (dout_status_cache != expected) reason |= FPGA_IO_FAULT_DOUT_STATUS;
    return reason;
}

/* 仅在已核对寄存器表后调用。保留DAC发送/自动刷新，强制硬件发0x8000。 */
static void fpga_io_request_safe_outputs(void)
{
    const uint16_t control = FPGA_FMC_READ(FPGA_REG_GLOBAL_CONTROL);
    FPGA_FMC_WRITE(FPGA_REG_GLOBAL_CONTROL,
                   (uint16_t)(control & (uint16_t)~FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
    FPGA_FMC_WRITE(FPGA_REG_DOUT_SAFE_VALUE, FPGA_DOUT_DEFAULT_SAFE_VALUE);
    FPGA_FMC_WRITE(FPGA_REG_DAC_GLOBAL_CONTROL,
                   FPGA_DAC_GLOBAL_ENABLE | FPGA_DAC_AUTO_REFRESH_ENABLE | FPGA_DAC_SAFE_REQUEST);
    __DSB();
    dout_expected_enabled = 0u;
    dout_shadow = FPGA_DOUT_DEFAULT_SAFE_VALUE;
}

/* DOUT安全序列：关总使能→写安全值→写目标值→查全局错误→开总使能→回读验证。
 * 顺序不可调换：配置完成前开总使能会让未知目标值直接上引脚。 */
static uint8_t fpga_io_dout_init(void)
{
    uint16_t control;

    control = FPGA_FMC_READ(FPGA_REG_GLOBAL_CONTROL);
    FPGA_FMC_WRITE(FPGA_REG_GLOBAL_CONTROL,
                   (uint16_t)(control & (uint16_t)~FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
    FPGA_FMC_WRITE(FPGA_REG_DOUT_SAFE_VALUE, FPGA_DOUT_DEFAULT_SAFE_VALUE);
    dout_shadow = (uint8_t)FPGA_DOUT_DEFAULT_SAFE_VALUE;
    FPGA_FMC_WRITE(FPGA_REG_DOUT_VALUE, dout_shadow);
    __DSB();

    /* 存在全局错误时保持总使能关闭，禁止进入工作态。 */
    fpga_io_fault_reason |= fpga_io_read_global_fault();
    if (fpga_io_fault_reason != 0u) return 0u;

    control = FPGA_FMC_READ(FPGA_REG_GLOBAL_CONTROL);
    FPGA_FMC_WRITE(FPGA_REG_GLOBAL_CONTROL,
                   (uint16_t)(control | FPGA_GLOBAL_CONTROL_DOUT_ENABLE));
    __DSB();
    dout_expected_enabled = 1u;

    fpga_io_fault_reason |= fpga_io_check_output_status();
    return fpga_io_fault_reason == 0u &&
        FPGA_FMC_READ(FPGA_REG_DOUT_APPLIED) == FPGA_DOUT_DEFAULT_SAFE_VALUE;
}

/* DIN配置：滤波+极性→等1个确认周期→W1C清上电沿→建立软件初态。
 * 不等够时间就清沿会把上电初态误留成"发生过边沿"。 */
static uint8_t fpga_io_din_init(void)
{
    FPGA_FMC_WRITE(FPGA_REG_DIN_FILTER_CFG, FPGA_DIN_DEFAULT_FILTER_CFG);
    FPGA_FMC_WRITE(FPGA_REG_DIN_ACTIVE_LOW_MASK, FPGA_DIN_DEFAULT_ACTIVE_LOW);
    __DSB();
    HAL_Delay(2);

    FPGA_FMC_WRITE(FPGA_REG_DIN_RISING, FPGA_DIN_VALID_MASK);
    FPGA_FMC_WRITE(FPGA_REG_DIN_FALLING, FPGA_DIN_VALID_MASK);
    __DSB();

    din_level_cache = (uint8_t)(FPGA_FMC_READ(FPGA_REG_DIN_ACTIVE) & FPGA_DIN_VALID_MASK);
    din_rising_cache = 0u;
    din_falling_cache = 0u;
    return 1u;
}

/* DAC安全序列：全程保持安全码0x8000输出，撤安全请求后才允许业务码值。
 * 刷新周期合法值0或≥2（1非法会报配置错）。
 *
 * 涉及寄存器（0x6C DAC_GLOBAL_CONTROL 各位）：
 *   bit0 全局发送使能（=0时引擎不消费任何发送请求）
 *   bit1 SAFE_REQUEST 安全请求（=1时任何发送帧内容强制为0x8000）
 *   bit2 自动刷新使能（=1时按0x6F周期在刷新边界自动抓影子值发送）
 *   常用组合：0x0002 仅安全请求 / 0x0007 使能+自动刷新+安全请求 /
 *             0x0005 使能+自动刷新业务输出（正常工作态）
 */
static uint8_t fpga_io_dac_init(void)
{
    /* 步骤1：0x6C=0x0002，请求安全态——配置期间三路串行DAC始终输出0x8000
     * （≈1.25V中点），且此时bit0=0，引擎不会发起任何SPI帧。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC_GLOBAL_CONTROL, FPGA_DAC_SAFE_REQUEST);

    /* 步骤2：0x6F=100，自动刷新周期=100*10us=1ms。单位10us；0=关闭，
     * 1=非法（FPGA报配置错），最小合法值2（20us）。复位默认即100。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC_REFRESH_PERIOD, FPGA_DAC_DEFAULT_REFRESH_10US);

    /* 步骤3：三路CFG_BASIC=0x3011，构成拆解：
     *   bit3:0 = 0001      芯片类型DAC8560（其他值FPGA不会发起发送）
     *   bit4   = 1         自动刷新边界抓取【最新影子值】
     *                      （=0则只会重发上次提交值，运行中改影子无效）
     *   bit12  = 1         通道使能
     *   bit13  = 1         提交模式（影子写入后需等DAC_COMMIT才生效）
     *   bit14  = 0         POWER_DOWN，FPGA不支持，置1会报配置错
     * 即0x3011 = 0x3000(使能+提交模式) | 0x0010(自动刷新影子) | 0x0001(类型) */
    FPGA_FMC_WRITE(FPGA_REG_DAC0_CFG_BASIC, FPGA_DAC_TYPE_DAC8560 |
                   FPGA_DAC_CFG_AUTO_REFRESH_SHADOW | FPGA_DAC_CFG_ENABLE |
                   FPGA_DAC_CFG_COMMIT_MODE);                                   /* A通道 */
    FPGA_FMC_WRITE(FPGA_REG_DAC1_CFG_BASIC, FPGA_DAC_TYPE_DAC8560 |
                   FPGA_DAC_CFG_AUTO_REFRESH_SHADOW | FPGA_DAC_CFG_ENABLE |
                   FPGA_DAC_CFG_COMMIT_MODE);                                   /* B通道 */
    FPGA_FMC_WRITE(FPGA_REG_DAC2_CFG_BASIC, FPGA_DAC_TYPE_DAC8560 |
                   FPGA_DAC_CFG_AUTO_REFRESH_SHADOW | FPGA_DAC_CFG_ENABLE |
                   FPGA_DAC_CFG_COMMIT_MODE);                                   /* C通道 */

    /* 步骤4：三路影子值置安全码0x8000（内部2.5V基准的中点，≈1.25V）。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC0_VALUE_SHADOW, FPGA_DAC_DEFAULT_SAFE_CODE);
    FPGA_FMC_WRITE(FPGA_REG_DAC1_VALUE_SHADOW, FPGA_DAC_DEFAULT_SAFE_CODE);
    FPGA_FMC_WRITE(FPGA_REG_DAC2_VALUE_SHADOW, FPGA_DAC_DEFAULT_SAFE_CODE);

    /* 步骤5：0x6D=0x0007，DAC_COMMIT写bit0/1/2=A/B/C三路同时立即提交
     * （抓取影子值并按A>B>C优先级由共享SPI引擎发送，每帧约4.8us）。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC_COMMIT, 0x0007u);

    /* 步骤6：0x6C=0x0007，开全局发送使能(bit0)+自动刷新(bit2)，
     * 暂时保持安全请求(bit1)。__DSB后等1ms，保证≥1个刷新边界内第一组
     * 安全帧已通过SPI完整发出。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC_GLOBAL_CONTROL, FPGA_DAC_GLOBAL_ENABLE |
                   FPGA_DAC_AUTO_REFRESH_ENABLE | FPGA_DAC_SAFE_REQUEST);
    __DSB();
    HAL_Delay(1);

    /* 步骤7：0x6C=0x0005，撤销安全请求(bit1=0)，保留使能+自动刷新——
     * 此后进入工作态：业务写影子值，下一个1ms刷新边界自动生效。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC_GLOBAL_CONTROL,
                   FPGA_DAC_GLOBAL_ENABLE | FPGA_DAC_AUTO_REFRESH_ENABLE);
    __DSB();

    /* 验证：三路APPLIED（最近一次完整发送的码）必须为安全码，
     * 且DAC_GLOBAL_STATUS.bit2（任一路配置错）为0，否则判初始化失败。 */
    return (FPGA_FMC_READ(FPGA_REG_DAC0_VALUE_APPLIED) == FPGA_DAC_DEFAULT_SAFE_CODE &&
            FPGA_FMC_READ(FPGA_REG_DAC1_VALUE_APPLIED) == FPGA_DAC_DEFAULT_SAFE_CODE &&
            FPGA_FMC_READ(FPGA_REG_DAC2_VALUE_APPLIED) == FPGA_DAC_DEFAULT_SAFE_CODE &&
            (FPGA_FMC_READ(FPGA_REG_DAC_GLOBAL_STATUS) & (1u << 2)) == 0u) ? 1u : 0u;
}

/* 写一路编码器配置影子并提交。
 *
 * 配置区每路8个16位字（基址B=0x38/0x40/0x48，CH0/CH1/CH2），写入先进影子，
 * 最后写B+7 CONTROL.bit0=1时影子一次性生效（单拍config_commit提交）。
 * 各偏移内容：
 *   B+0 CFG_BASIC    = 协议(bit3:0) | 位数<<4(bit9:4) | bit10通道使能
 *                      例：BiSS-C 24位使能 = 0x0001|(24<<4)|0x0400 = 0x0581
 *                          EnDat2.2 25位使能 = 0x0003|(25<<4)|0x0400 = 0x0593
 *   B+1 CLOCK_DIV    = 串行时钟分频。CLK=50MHz/[2*(div+1)]，div=24→1MHz
 *   B+2/B+3 PERIOD   = 自动采集周期32位（B+2低字/B+3高字），单位20ns
 *                      50000=1ms；0=不自动。三路共用公共触发，周期应一致
 *   B+4 ACK_TIMEOUT  = 帧头等待超时(20ns单位)。BiSS-C=2000(40us)，EnDat=250(5us)
 *   B+5 FRAME_TIMEOUT= 整帧超时(20ns单位)，应用固定5000(100us)
 *   B+6 LINE_DELAY   = RTL未连线，纯占位，恒写0
 *   B+7 CONTROL      = 写bit0=1提交影子、bit1=1单次启动、bit5自动采集使能(读写位)、
 *                      bit6=1中止。⚠️ 写本寄存器时bit5直接设定自动状态，
 *                      发任何命令都必须带上希望保留的bit5（如COMMIT+AUTO=0x0021）
 */
static void fpga_io_enc_write_config(uint8_t ch, uint8_t protocol, uint8_t bits,
                                     uint16_t clock_div, uint32_t period_clks,
                                     uint16_t ack_timeout, uint8_t auto_enable)
{
    uint16_t base = (uint16_t)(FPGA_REG_ENC0_CFG_BASIC +
                               (uint16_t)ch * FPGA_REG_ENC_CHANNEL_STRIDE);

    FPGA_FMC_WRITE(base, (uint16_t)((protocol & 0x000Fu) |
                                    ((uint16_t)(bits & 0x3Fu) << 4) |
                                    FPGA_ENC_CFG_ENABLE));
    FPGA_FMC_WRITE((uint16_t)(base + 1u), clock_div);
    FPGA_FMC_WRITE((uint16_t)(base + 2u), (uint16_t)(period_clks & 0xFFFFu));
    FPGA_FMC_WRITE((uint16_t)(base + 3u), (uint16_t)(period_clks >> 16));
    FPGA_FMC_WRITE((uint16_t)(base + 4u), ack_timeout);
    FPGA_FMC_WRITE((uint16_t)(base + 5u), FPGA_IO_ENC_FRAME_TIMEOUT_20NS);
    FPGA_FMC_WRITE((uint16_t)(base + 6u), 0u);   /* LINE_DELAY未连线，恒0 */
    FPGA_FMC_WRITE((uint16_t)(base + 7u),
                   (uint16_t)(FPGA_ENC_CONTROL_COMMIT |
                              (auto_enable ? FPGA_ENC_CONTROL_AUTO_ENABLE : 0u)));
    __DSB();
}

/* ENC初始化：配置自动和由TIM1触发的通道，启动采集后检查配置锁存故障。 */
static uint8_t fpga_io_enc_init(void)
{
    uint8_t ch;
    uint8_t ok = 1u;

    for (ch = 0u; ch < FPGA_IO_ENC_CH_COUNT; ch++) {
        const enc_default_cfg_t *def = &enc_default_cfg[ch];
        const uint8_t auto_enable = (uint8_t)!((ch == 0u && FPGA_IO_CH0_SYNC_DIAG) ||
                                              (ch == 2u && FPGA_IO_CH2_SYNC_CLOSED_LOOP));

        fpga_io_enc_write_config(ch, def->protocol, def->bits, def->clock_div,
                                 def->period_clks, def->ack_timeout, auto_enable);
        enc_cache[ch].position = 0u;
        enc_cache[ch].multiturn = 0u;
        enc_cache[ch].sample_seq = 0u;
        enc_cache[ch].status = 0u;
        enc_cache[ch].proto_status = 0u;
        enc_cache[ch].error_count = 0u;
        enc_cache[ch].window_seq = 0u;
        enc_cache[ch].new_sample = 0u;
        enc_cache[ch].online = 0u;
        enc_cache[ch].direction_reversed = 0u;
        enc_cache[ch].mechanical_zero = 0u;
        enc_pub_seq[ch] = 0u;
        enc_has_sample[ch] = 0u;
    }
    enc_last_snapshot_seq = 0u;
    enc_fresh_mask = 0u;

    /* 写0x50=0x0001（SYNC_START）：三路在同一50MHz时钟拍启动首帧采集，
     * 并清零公共周期计数器，此后FPGA按REQUEST_PERIOD自动周期触发。 */
    FPGA_FMC_WRITE(FPGA_REG_ENC_GLOBAL_COMMAND, FPGA_ENC_GLOBAL_SYNC_START);
    __DSB();

#if FPGA_IO_CH0_SYNC_DIAG
    fpga_ch0_sync_diag = (FPGA_IO_Ch0SyncDiag_t){0};
    ch0_sync_sequence = (EncoderSyncSequence){0};
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    fpga_ch2_sync_diag = (FPGA_IO_EncoderSyncDiag_t){0};
    ch2_sync_sequence = (EncoderSyncSequence){0};
#endif
#if FPGA_IO_CH0_SYNC_DIAG || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    /* Allow an initial global transaction to finish before priming TIM1 sampling. */
    HAL_Delay(1);
    fpga_io_enc_start_synchronized();
#endif

    /* 等3ms（≥2个1ms采集周期），让每路至少完成一次完整事务后再校验配置。 */
    HAL_Delay(3);

    /* 检查三路STATUS.bit9：配置非法锁存位（协议/位数组合非法时FPGA置1，
     * 且保持到FPGA复位，无清除命令）。为1说明该路配置不被接受。 */
    for (ch = 0u; ch < FPGA_IO_ENC_CH_COUNT; ch++) {
        uint16_t status = FPGA_FMC_READ((uint16_t)(FPGA_REG_ENC0_STATUS +
                                         (uint16_t)ch * FPGA_REG_ENC_CHANNEL_STRIDE));
        if ((status & (1u << 9)) != 0u) {
            ok = 0u;
        }
    }
    return ok;
}

int FPGA_IO_Init(void)
{
    int err = 0;

    fpga_io_ready = 0u;
    fpga_io_init_errors = FPGA_IO_ERR_GLOBAL;
    fpga_io_fault_reason = 0u;
    fpga_io_global_error = 0u;
    dac_direction_flips = 0u;
    dout_expected_enabled = 0u;
    dout_status_cache = 0u;
    digital_snapshot_cache = 0u;

    /* 1. 就绪等待与身份/版本校验；版本不匹配只允许诊断，直接返回。 */
    if (!fpga_io_wait_ready(500u)) {
        return (int)FPGA_IO_ERR_GLOBAL;
    }
    if (FPGA_FMC_READ(FPGA_REG_FPGA_VERSION) != FPGA_FPGA_VERSION_VALUE ||
        FPGA_FMC_READ(FPGA_REG_REGMAP_VERSION) != FPGA_REGMAP_VERSION_VALUE) {
        return (int)FPGA_IO_ERR_GLOBAL;
    }
    fpga_io_fault_reason = fpga_io_read_global_fault();
    if (fpga_io_fault_reason != 0u) {
        fpga_io_request_safe_outputs();
        fpga_io_fault_reason |= fpga_io_check_output_status();
        return (int)FPGA_IO_ERR_GLOBAL;
    }

    /* 2~5. 依次初始化四类功能，顺序有安全要求，单项失败不阻断其余项。 */
    if (!fpga_io_dout_init()) {
        err |= (int)FPGA_IO_ERR_DOUT;
    }
    if (!fpga_io_din_init()) {
        err |= (int)FPGA_IO_ERR_DIN;
    }
    if (fpga_io_fault_reason == 0u && !fpga_io_dac_init()) {
        err |= (int)FPGA_IO_ERR_DAC;
    }
    if (!fpga_io_enc_init()) {
        err |= (int)FPGA_IO_ERR_ENC;
    }

    fpga_io_fault_reason |= fpga_io_check_output_status();
    if (fpga_io_fault_reason & FPGA_IO_FAULT_GLOBAL_ERROR) err |= (int)FPGA_IO_ERR_GLOBAL;
    if (fpga_io_fault_reason & FPGA_IO_FAULT_DOUT_STATUS) err |= (int)FPGA_IO_ERR_DOUT;
    if (err != 0) {
        fpga_io_request_safe_outputs();
        fpga_io_fault_reason |= fpga_io_check_output_status();
    }
    fpga_io_init_errors = (uint8_t)err;
    fpga_io_ready = (err == 0) ? 1u : 0u;
    service_cycle = 0u;

    /* 清写请求槽：Init期间TIM1未启动，槽不可能被置位，防御性清零。 */
    req_dac_flag = 0u;
    req_dout_flag = 0u;
    req_dout_en_flag = 0u;
    dac_applied_cache[0] = 0u;
    dac_applied_cache[1] = 0u;
    dac_applied_cache[2] = 0u;
    return err;
}

/*=============================================================================
 * 1ms周期服务（非阻塞）
 *============================================================================*/

static uint32_t fpga_io_enc_position_count(uint8_t ch, uint32_t raw)
{
    if ((FPGA_IO_CH0_BISS18_NORMALIZE && ch == 0u) || (FPGA_IO_CH2_BISS18_NORMALIZE && ch == 2u)) {
        raw = (raw & FPGA_IO_BISS_POSITION_MASK) << FPGA_IO_BISS_TO_CONTROL_SHIFT;
    }
    if ((FPGA_IO_CH2_ZERO_COUNT != 0u || FPGA_IO_CH2_REVERSE_COORDINATE) && ch == 2u) {
        raw = FPGA_IO_CH2_REVERSE_COORDINATE ? FPGA_IO_CH2_ZERO_COUNT - raw :
                                              raw - FPGA_IO_CH2_ZERO_COUNT;
        raw &= FPGA_IO_ENC_CONTROL_POSITION_MASK;
    }
    raw = FPGA_IO_ENC_OrientCount(&enc_cache[ch], raw);
    if (enc_cache[ch].mechanical_zero != 0u)
        return (raw - enc_cache[ch].mechanical_zero) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
    return raw;
}

/* CH0方位/CH2横滚的位置进入闭环：无效帧(CRC错/配置错/本帧无效)的位置和
 * 序号一律不发布，缓存保持上一笔有效值。CH1不参与控制，保持原样。 */
static int fpga_io_closed_loop_channel(uint8_t ch)
{
    return ch == 0u || ch == 2u;
}

static int fpga_io_sample_is_new(uint8_t ch, uint16_t status, uint16_t seq)
{
    return FPGA_IO_ENC_StatusValid(status) &&
           (!enc_has_sample[ch] || seq != enc_cache[ch].sample_seq);
}

static void fpga_io_publish_closed_loop_sample(uint8_t ch, uint32_t raw, uint16_t seq)
{
    FPGA_IO_Enc_t *const cache = &enc_cache[ch];
    if (FPGA_IO_CH2_BISS18_NORMALIZE && ch == 2u && raw > FPGA_IO_BISS_POSITION_MASK) {
        /* A wider word is outside the selected native format. Keep the last good position. */
        cache->online = 0u;
        return;
    }
    cache->position = fpga_io_enc_position_count(ch, raw);
    cache->sample_seq = seq;
    cache->new_sample = 1u;
    enc_has_sample[ch] = 1u;
    enc_fresh_mask |= (uint8_t)(1u << ch);
    cache->online = 1u;
}

/* 简化对照版本：读取三路编码器的单圈位置及采集正确性相关信息。
 * 每路读取的数据含义如下：
 *   - status（base+2）：编码器通道状态；bit0/bit1用于判断在线，bit3表示
 *     最近一次采集帧的位置数据有效；
 *   - sample_seq（base+4）：FPGA成功完成的编码器采样序号，用于识别新样本；
 *   - error_count（base+5）：FPGA累计的CRC/帧错误计数，用于判断采集正确性；
 *   - position（base+0/base+1）：单圈位置32位值，仅在有效新样本时读取。
 * 本函数不读取多圈位置和协议状态，保留原完整函数不变；测试时可将1ms服务
 * 调用切换到本函数，对比FMC访问耗时。 */
static void fpga_io_enc_snapshot_service_simple(void)
{
    uint16_t info;
    uint8_t ch;
    uint8_t retry;

    /* 快照触发和序号确认流程与完整版本保持一致，保证两种测试可比较。 */
    FPGA_FMC_WRITE(FPGA_REG_ENC_GLOBAL_COMMAND, FPGA_ENC_GLOBAL_SNAPSHOT);
    __DSB();

    /* 等待FPGA生成一个序号不同且VALID的冻结快照。 */
    info = FPGA_FMC_READ(FPGA_REG_ENC_SNAPSHOT_INFO);
    for (retry = 1u; retry < FPGA_IO_SNAPSHOT_RETRY; retry++) {
        if ((info & FPGA_ENC_SNAPSHOT_VALID) != 0u &&
            (info & 0x7FFFu) != enc_last_snapshot_seq) break;
        info = FPGA_FMC_READ(FPGA_REG_ENC_SNAPSHOT_INFO);
    }
    /* 没有新快照则沿用上次位置缓存，避免读取未完成的数据。 */
    if ((info & FPGA_ENC_SNAPSHOT_VALID) == 0u ||
        (info & 0x7FFFu) == enc_last_snapshot_seq) return;
    enc_last_snapshot_seq = (uint16_t)(info & 0x7FFFu);

    for (ch = 0u; ch < FPGA_IO_ENC_CH_COUNT; ch++) {
        FPGA_IO_Enc_t *cache = &enc_cache[ch];
        uint16_t base = (uint16_t)(FPGA_REG_ENC_VALID_SNAPSHOT_BASE +
                                   (uint16_t)ch * FPGA_REG_ENC_CHANNEL_STRIDE);
        /* 简化路径每路固定读取状态、样本序号和CRC错误累计值；只有新有效
         * 样本才再读单圈位置的低、高两个16位寄存器，不读取多圈/协议字段。 */
        uint16_t status = FPGA_FMC_READ((uint16_t)(base + 2u));
        uint16_t seq = FPGA_FMC_READ((uint16_t)(base + 4u));
        uint16_t error_count = FPGA_FMC_READ((uint16_t)(base + 5u));

        cache->status = status;
        cache->error_count = error_count;
        if (fpga_io_closed_loop_channel(ch)) {
            if (fpga_io_sample_is_new(ch, status, seq)) {
                const uint32_t raw = (uint32_t)FPGA_FMC_READ(base) |
                                     ((uint32_t)FPGA_FMC_READ((uint16_t)(base + 1u)) << 16);
                fpga_io_publish_closed_loop_sample(ch, raw, seq);
            } else if (!FPGA_IO_ENC_StatusValid(status)) cache->online = 0u;
        } else {
            if ((status & (1u << 3)) != 0u && seq != cache->sample_seq) {
                const uint32_t raw = (uint32_t)FPGA_FMC_READ(base) |
                                     ((uint32_t)FPGA_FMC_READ((uint16_t)(base + 1u)) << 16);
                cache->position = fpga_io_enc_position_count(ch, raw);
                cache->sample_seq = seq;
                cache->new_sample = 1u;
            }
            cache->online = (uint8_t)((status & 0x0003u) == 0x0003u);
        }
    }
}

/*=============================================================================
 * FPGA自动最新值窗口读取（编码器数据主路径）
 *
 * 去重语义：只有窗口发布序号与本地记录 enc_last_snapshot_seq 不同时，
 *           才认为有一帧新数据，从而保证业务层拿到的都是新样本，
 *           同一帧不会被重复发布。
 *============================================================================*/
static void fpga_io_enc_auto_window_service(void)
{
    uint16_t info;
    uint16_t seq;
    uint32_t pos[FPGA_IO_ENC_CH_COUNT];
    uint16_t squ[FPGA_IO_ENC_CH_COUNT];
    uint16_t stu[FPGA_IO_ENC_CH_COUNT];
    uint16_t ecu[FPGA_IO_ENC_CH_COUNT];
    uint8_t  retry;
    uint8_t  ch;

    /* 1. 读窗口发布头。此寄存器由 FPGA 自动更新，读一次即可拿到发布序号。*/
    info = FPGA_FMC_READ(FPGA_REG_ENC_AUTO_INFO);

    /* 2. 有效性检查*/
    if ((info & FPGA_ENC_SNAPSHOT_VALID) == 0u) return;

    /* 3. 提取发布序号（低 15 位）。FPGA 每发布一批该序号 +1，
     *    用它与本地记录比较来判断是否真的是新数据。 */
    seq = (uint16_t)(info & 0x7FFFu);

    /* 4. 去重判断：若序号与上次处理过的相同，说明这一批我们已经
     *    读过了，直接 return，不重复更新缓存、不重复上报。 */
    if (seq == enc_last_snapshot_seq) return;

    /* 5. seqlock 读取：窗口 15 个 half-word 由 FPGA 在单拍整体锁存，但本函数
     *    要分 15 次 FMC 读才能搬完（约 2~3us）。期间 FPGA 可能又发布了一批
     *    （实测约 2~3 次/ms，碰撞概率 ≈0.5%），此时读到的 32 位位置会由
     *    "上一批的高半字 + 这一批的低半字"拼接而成——即位置撕裂，表现为
     *    单帧速度巨大跳变。因此读前读后各取一次发布序号，一致才提交。 */
    for (retry = 0u; retry < FPGA_IO_SNAPSHOT_RETRY; retry++) {
        /* 5a. 先把整批 15 个字读进局部副本，不直接写缓存。 */
        for (ch = 0u; ch < FPGA_IO_ENC_CH_COUNT; ch++) {
            uint16_t base = (uint16_t)(FPGA_REG_ENC_AUTO_WINDOW_BASE +
                                       (uint16_t)ch * 5u);

            pos[ch] = (uint32_t)FPGA_FMC_READ(base) |
                      ((uint32_t)FPGA_FMC_READ((uint16_t)(base + 1u)) << 16);
            squ[ch] = FPGA_FMC_READ((uint16_t)(base + 2u));
            stu[ch] = FPGA_FMC_READ((uint16_t)(base + 3u));
            ecu[ch] = FPGA_FMC_READ((uint16_t)(base + 4u));
        }

        /* 5b. 复核发布序号：一致=本批未被覆盖，数据自洽；否则整批重读。 */
        info = FPGA_FMC_READ(FPGA_REG_ENC_AUTO_INFO);
        if ((info & FPGA_ENC_SNAPSHOT_VALID) == 0u) return;
        if ((uint16_t)(info & 0x7FFFu) != seq) {
            seq = (uint16_t)(info & 0x7FFFu);
            if (seq == enc_last_snapshot_seq) return;   /* 期间已被消费，本轮结束 */
            continue;
        }

        /* 5c. 提交到缓存。new_sample 只在"该路自身序号变化"时置位：窗口是
         *     "任一路更新即整包发布"，其余两路只是被重读一遍，并非新样本。 */
        for (ch = 0u; ch < FPGA_IO_ENC_CH_COUNT; ch++) {
            FPGA_IO_Enc_t *cache = &enc_cache[ch];

            cache->status      = stu[ch];
            cache->error_count = ecu[ch];
            cache->window_seq  = seq;
            if (fpga_io_closed_loop_channel(ch)) {
                /* Fault status is visible immediately. The feedback value always
                 * stays in the calibrated coordinate, including through faults. */
                if (fpga_io_sample_is_new(ch, stu[ch], squ[ch])) {
                    fpga_io_publish_closed_loop_sample(ch, pos[ch], squ[ch]);
                } else if (!FPGA_IO_ENC_StatusValid(stu[ch])) cache->online = 0u;
            } else {
                cache->position = pos[ch];
                cache->sample_seq = squ[ch];
                cache->online = (uint8_t)((stu[ch] & 0x0003u) == 0x0003u);
                if (squ[ch] != enc_pub_seq[ch]) {
                    enc_pub_seq[ch] = squ[ch];
                    cache->new_sample = 1u;
                }
            }
        }
        enc_last_snapshot_seq = seq;
        return;
    }
    /* 6. 重试耗尽（极端高负载）：本轮不更新缓存。宁可丢一次样本，也不把
     *    撕裂值写进缓存污染测速与安全判定。 */
}

/* 消费主循环写请求，调用前须检查硬件联锁。 */
static void fpga_io_apply_output_requests(void)
{
    if (req_dac_flag != 0u) {
        for (uint8_t dac_channel = 0u; dac_channel < FPGA_IO_DAC_CH_COUNT; ++dac_channel) {
            if ((req_dac_flag & (1u << dac_channel)) != 0u) {
                FPGA_FMC_WRITE((uint16_t)(FPGA_REG_DAC0_VALUE_SHADOW +
                                          (uint16_t)dac_channel * 4u), req_dac_code[dac_channel]);
            }
        }
        __DSB();
        req_dac_flag = 0u;
    }
    if (req_dout_flag != 0u) {
        /* 影子在本上下文合成后整字写：6位同拍原子更新。 */
        dout_shadow = (uint8_t)((dout_shadow & (uint8_t)~req_dout_mask) |
                                (req_dout_value & req_dout_mask));
        FPGA_FMC_WRITE(FPGA_REG_DOUT_VALUE, dout_shadow);
        __DSB();
        req_dout_flag = 0u;
    }
    if (req_dout_en_flag != 0u) {
        uint16_t control = FPGA_FMC_READ(FPGA_REG_GLOBAL_CONTROL);

        if (req_dout_en != 0u) {
            control |= FPGA_GLOBAL_CONTROL_DOUT_ENABLE;
        } else {
            control &= (uint16_t)~FPGA_GLOBAL_CONTROL_DOUT_ENABLE;
        }
        FPGA_FMC_WRITE(FPGA_REG_GLOBAL_CONTROL, control);
        __DSB();
        dout_expected_enabled = req_dout_en;
        req_dout_en_flag = 0u;
    }

    /* 未控制的CH1保持安全码；CH0/CH2不被本服务覆盖。 */
    FPGA_FMC_WRITE(FPGA_REG_DAC1_VALUE_SHADOW, FPGA_DAC_DEFAULT_SAFE_CODE);
    __DSB();
}

/* 仅TIM1 1ms中断：检查输出联锁、处理写请求、更新输入缓存。 */
void FPGA_IO_1msIsrService(void)
{
    uint16_t rising;
    uint16_t falling;
    uint8_t reason;

    enc_fresh_mask = 0u;
    /* Initialization failure is latched until reset/reinitialization. */
    if (fpga_io_ready == 0u) return;

    /* 先检查硬件联锁，再接受本拍的DAC/DOUT写操作或进入控制环。 */
    reason = fpga_io_check_output_status();
    if (fpga_io_fault_reason == 0u && reason != 0u) {
        fpga_io_fault_reason = reason;
        req_dac_flag = req_dout_flag = req_dout_en_flag = 0u;
        fpga_io_request_safe_outputs();
    } else {
        fpga_io_fault_reason |= reason;
    }
    if (fpga_io_fault_reason == 0u) fpga_io_apply_output_requests();

    /* 1. 编码器快照读取，更新三路缓存。 */
    fpga_io_enc_auto_window_service();
#if FPGA_IO_CH0_SYNC_DIAG
    fpga_io_enc_sync_diag_tick(&fpga_ch0_sync_diag, &ch0_sync_sequence,
                               enc_cache[0].sample_seq, (enc_cache[0].status & (1u << 3)) != 0u);
#endif
#if FPGA_IO_CH2_SYNC_CLOSED_LOOP
    fpga_io_enc_sync_diag_tick(&fpga_ch2_sync_diag, &ch2_sync_sequence,
                               enc_cache[2].sample_seq, FPGA_IO_ENC_FeedbackValid(&enc_cache[2]));
#endif
#if FPGA_IO_CH0_SYNC_DIAG || FPGA_IO_CH2_SYNC_CLOSED_LOOP
    /* Read the previous frame before starting the next one. */
    fpga_io_enc_start_synchronized();
#endif

    /* 2. 刷新DIN电平和DOUT实际生效值；输入边沿先留存再按读到的掩码W1C回写
     *（只清已处理位，清除同拍的新事件FPGA优先保留，不丢失）。 */
    rising = FPGA_FMC_READ(FPGA_REG_DIN_RISING) & FPGA_DIN_VALID_MASK;
    falling = FPGA_FMC_READ(FPGA_REG_DIN_FALLING) & FPGA_DIN_VALID_MASK;
    const uint32_t filtered = FPGA_FMC_READ(FPGA_REG_DIN_FILTERED) & FPGA_DIN_VALID_MASK;
    const uint32_t active = FPGA_FMC_READ(FPGA_REG_DIN_ACTIVE) & FPGA_DIN_VALID_MASK;
    const uint32_t applied = FPGA_FMC_READ(FPGA_REG_DOUT_APPLIED) & FPGA_DOUT_VALID_MASK;
    din_level_cache = (uint8_t)active;
    digital_snapshot_cache = filtered | (active << 8) | (applied << 16) | (1u << 24);
    if (rising != 0u) {
        din_rising_cache |= (uint8_t)rising;
        FPGA_FMC_WRITE(FPGA_REG_DIN_RISING, rising);
    }
    if (falling != 0u) {
        din_falling_cache |= (uint8_t)falling;
        FPGA_FMC_WRITE(FPGA_REG_DIN_FALLING, falling);
    }

    /* 3. 每100ms缓存DAC实际生效值，供主循环查询。 */
    service_cycle++;
    if ((service_cycle % 100u) == 0u) {
        dac_applied_cache[0] = FPGA_FMC_READ(FPGA_REG_DAC0_VALUE_APPLIED);
        dac_applied_cache[1] = FPGA_FMC_READ(FPGA_REG_DAC1_VALUE_APPLIED);
        dac_applied_cache[2] = FPGA_FMC_READ(FPGA_REG_DAC2_VALUE_APPLIED);
    }
}

void FPGA_IO_GetDigitalSnapshot(FPGA_IO_DigitalSnapshot_t *out)
{
    const uint32_t snapshot = digital_snapshot_cache;
    out->din_filtered = (uint8_t)snapshot;
    out->din_active = (uint8_t)(snapshot >> 8);
    out->dout_applied = (uint8_t)(snapshot >> 16);
    out->valid = (uint8_t)(snapshot >> 24);
}

/*=============================================================================
 * DIN接口
 *============================================================================*/
uint8_t FPGA_IO_DIN_Level(void)
{
    return din_level_cache;
}

uint8_t FPGA_IO_DIN_TakeRising(void)
{
    uint8_t events;
    uint32_t primask = __get_PRIMASK();

    /* 短临界区（<1us）：取走清零与ISR内"|="累积互斥，防丢失更新。 */
    __disable_irq();
    events = din_rising_cache;
    din_rising_cache = 0u;
    __set_PRIMASK(primask);
    return events;
}

uint8_t FPGA_IO_DIN_TakeFalling(void)
{
    uint8_t events;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    events = din_falling_cache;
    din_falling_cache = 0u;
    __set_PRIMASK(primask);
    return events;
}

/*=============================================================================
 * DOUT接口（主循环上下文；写为请求语义，读取走ISR缓存）
 *============================================================================*/
void FPGA_IO_DOUT_Set(uint8_t mask, uint8_t value)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (fpga_io_ready != 0u && fpga_io_fault_reason == 0u) {
        req_dout_mask = (uint8_t)(mask & FPGA_DOUT_VALID_MASK);
        req_dout_value = (uint8_t)(value & FPGA_DOUT_VALID_MASK);
        __DMB();
        req_dout_flag = 1u;
    }
    __set_PRIMASK(primask);
}

uint8_t FPGA_IO_DOUT_GetShadow(void)
{
    return dout_shadow;
}

uint8_t FPGA_IO_DOUT_GetApplied(void)
{
    return (uint8_t)(digital_snapshot_cache >> 16);
}

void FPGA_IO_DOUT_Enable(uint8_t enable)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (fpga_io_ready != 0u && fpga_io_fault_reason == 0u) {
        req_dout_en = (enable != 0u) ? 1u : 0u;
        __DMB();
        req_dout_en_flag = 1u;
    }
    __set_PRIMASK(primask);
}

uint8_t FPGA_IO_DOUT_SafeActive(void)
{
    return (dout_status_cache & FPGA_DOUT_STATUS_SAFE_ACTIVE) ? 1u : 0u;
}

/*=============================================================================
 * DAC接口（主循环上下文；写为请求语义，读取走ISR缓存）
 *============================================================================*/
int FPGA_IO_DAC_Set(uint8_t ch, uint16_t code)
{
    uint32_t mask;
    if (fpga_io_ready == 0u || ch >= FPGA_IO_DAC_CH_COUNT) {
        return -1;
    }
#if FPGA_IO_CH0_SYNC_DIAG_ONLY
    if (code != FPGA_DAC_DEFAULT_SAFE_CODE) return -1;
#endif
    /* 提交写请求：影子值由ISR写入，下一个1ms刷新边界生效（合计延迟≤2ms）。 */
    mask = __get_PRIMASK();
    __disable_irq();
    if (fpga_io_fault_reason != 0u) {
        __set_PRIMASK(mask);
        return -1;
    }
    req_dac_code[ch] = code;
    __DMB();
    req_dac_flag |= (uint8_t)(1u << ch);
    __set_PRIMASK(mask);
    return 0;
}

uint16_t FPGA_IO_DAC_GetApplied(uint8_t ch)
{
    if (ch >= FPGA_IO_DAC_CH_COUNT) {
        return 0u;
    }
    return dac_applied_cache[ch];   /* ISR每100ms回读的实际生效值缓存 */
}

/* ⚠️ 仅1ms中断上下文调用（控制环直写影子，不占请求槽）：主循环禁止调用。
 * 写后由FPGA_IO_DAC_CommitIsr同步提交或下一个FPGA刷新边界生效。 */
void FPGA_IO_DAC_WriteIsr(uint8_t ch, uint16_t code)
{
    if (fpga_io_ready == 0u || fpga_io_fault_reason != 0u || ch >= FPGA_IO_DAC_CH_COUNT) {
        return;
    }
#if FPGA_IO_CH0_SYNC_DIAG_ONLY
    if (code != FPGA_DAC_DEFAULT_SAFE_CODE) return;
#endif
    FPGA_FMC_WRITE((uint16_t)(FPGA_REG_DAC0_VALUE_SHADOW + (uint16_t)ch * 4u), code);
    __DSB();
}

/* ⚠️ 仅1ms中断上下文调用：在控制环更新完各轴DAC影子后立即写DAC_COMMIT，
 * 同步触发FPGA串行DAC发送，消除TIM1与FPGA自动刷新之间的0~1ms拍频抖动。 */
void FPGA_IO_DAC_CommitIsr(uint8_t channel_mask)
{
    const uint16_t mask = (uint16_t)(channel_mask & 0x07u);
    if (fpga_io_ready == 0u || fpga_io_fault_reason != 0u || mask == 0u) {
        return;
    }
#if FPGA_IO_CH0_SYNC_DIAG_ONLY
    return;
#else
    FPGA_FMC_WRITE(FPGA_REG_DAC_COMMIT, mask);
    __DSB();
#endif
}

/*=============================================================================
 * ENC接口
 *============================================================================*/
const FPGA_IO_Enc_t *FPGA_IO_ENC_Data(uint8_t ch)
{
    if (ch >= FPGA_IO_ENC_CH_COUNT) {
        return 0;
    }
    enc_cache[ch].new_sample = 0u;   /* 读取即消费新样本标志 */
    return &enc_cache[ch];
}

uint32_t FPGA_IO_ENC_Position(uint8_t ch)
{
    if (ch >= FPGA_IO_ENC_CH_COUNT) {
        return 0u;
    }
    return enc_cache[ch].position;
}

static uint8_t dac_direction_reversed(uint8_t axis)
{
    const uint8_t reversed = (dac_direction_flips >> axis) & 1u;
    return reversed ^ (uint8_t)(axis == 2u && FPGA_IO_CH2_REVERSE_DAC);
}

float FPGA_IO_DAC_Voltage(uint8_t ch, float control_voltage)
{
    if (!fpga_io_closed_loop_channel(ch) || !dac_direction_reversed(ch) || control_voltage == 0.0f)
        return control_voltage;
    return -control_voltage;
}

uint8_t FPGA_IO_DirectionAxis(uint8_t axis, uint8_t measurement)
{
    if (!fpga_io_closed_loop_channel(axis) || measurement > 1u) return 0u;
    const uint8_t reversed = measurement ? enc_cache[axis].direction_reversed ^
        (uint8_t)(axis == 2u && FPGA_IO_CH2_REVERSE_COORDINATE) : dac_direction_reversed(axis);
    return (uint8_t)(reversed + 1u);
}

uint8_t FPGA_IO_SetDirectionAxis(uint8_t axis, uint8_t measurement, uint8_t direction)
{
    const uint8_t current = FPGA_IO_DirectionAxis(axis, measurement);
    if (current == 0u || (direction != 1u && direction != 2u) ||
        fpga_io_ready == 0u || fpga_io_fault_reason != 0u) return 0u;
    if (direction == current) return 1u;

    if (measurement) {
        FPGA_IO_Enc_t *sample = &enc_cache[axis];
        sample->position = (0u - sample->position) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
        sample->mechanical_zero = (0u - sample->mechanical_zero) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
        sample->direction_reversed ^= 1u;
    } else {
        dac_direction_flips ^= (uint8_t)(1u << axis);
    }
    return 1u;
}

uint8_t FPGA_IO_DirectionsMatchedAxis(uint8_t axis)
{
    return fpga_io_closed_loop_channel(axis) &&
           enc_cache[axis].direction_reversed == ((dac_direction_flips >> axis) & 1u);
}

uint8_t FPGA_IO_ENC_SetMechanicalZeroNow(uint8_t ch)
{
    if (!fpga_io_closed_loop_channel(ch) || fpga_io_ready == 0u || fpga_io_fault_reason != 0u ||
        (enc_fresh_mask & (1u << ch)) == 0u || !FPGA_IO_ENC_FeedbackValid(&enc_cache[ch])) {
        return 0u;
    }

    FPGA_IO_Enc_t *sample = &enc_cache[ch];
    sample->mechanical_zero = (sample->position + sample->mechanical_zero) & FPGA_IO_ENC_CONTROL_POSITION_MASK;
    sample->position = 0u;
    return 1u;
}

uint8_t FPGA_IO_ENC_RestoreMechanicalZero(uint8_t ch,uint32_t offset)
{
    if (!fpga_io_closed_loop_channel(ch) || offset > FPGA_IO_ENC_CONTROL_POSITION_MASK ||
        fpga_io_ready == 0u || fpga_io_fault_reason != 0u || enc_has_sample[ch])
        return 0u;
    enc_cache[ch].mechanical_zero = offset;
    return 1u;
}

/* ⚠️ 运行期禁止调用：本函数直接访问FMC（配置影子+提交序列），违反
 * "全部FMC访问仅在1ms中断"规则。当前仅允许在FPGA_IO_Init()流程内
 * 使用；如需运行期改配置，须扩展为写请求机制（见分步实施计划）。 */
int FPGA_IO_ENC_Config(uint8_t ch, uint8_t protocol, uint8_t bits,
                       uint16_t clock_div, uint32_t period_clks, uint8_t auto_enable)
{
    uint16_t ack_timeout;

    if (ch >= FPGA_IO_ENC_CH_COUNT || protocol == 0u || bits == 0u || bits > 32u) {
        return -1;
    }
    /* ACK超时按协议自动取已验证值：BiSS-C帧头窗口需40us，EnDat 5us足够。 */
    ack_timeout = (protocol == FPGA_ENC_PROTOCOL_BISSC) ? 2000u : 250u;

    fpga_io_enc_write_config(ch, protocol, bits, clock_div, period_clks,
                             ack_timeout, auto_enable);
    if (auto_enable != 0u) {
        /* 重新对齐三路公共自动周期并同步启动。 */
        FPGA_FMC_WRITE(FPGA_REG_ENC_GLOBAL_COMMAND, FPGA_ENC_GLOBAL_SYNC_START);
        __DSB();
    }
    return 0;
}

/*=============================================================================
 * 诊断接口
 *============================================================================*/
uint8_t FPGA_IO_Ready(void)
{
    return fpga_io_ready;
}

uint8_t FPGA_IO_Fault(void)
{
    return fpga_io_fault_reason != 0u;
}

uint8_t FPGA_IO_FaultReason(void)
{
    return fpga_io_fault_reason;
}

uint8_t FPGA_IO_InitErrors(void)
{
    return fpga_io_init_errors;
}

uint16_t FPGA_IO_GlobalError(void)
{
    return fpga_io_global_error;
}
