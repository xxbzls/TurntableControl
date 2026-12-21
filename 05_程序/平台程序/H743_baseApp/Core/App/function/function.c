/*=============================================================================
 * 业务功能模块（Function）
 *
 * 各业务功能函数的统一实现位置；app_task只负责初始化链与调度入口，
 * 周期控制由本模块用BSP_TimerCheck软定时器（Bsp/bsp_util）自行管理。
 *
 * 本工程为FPGA数据交互基础工程：仅保留FPGA框架与数据交互功能，
 * 电机闭环控制在姊妹工程H743_testApp中（2026-10-05拆分）。
 *============================================================================*/
#include "function.h"
#include "stm32h7xx.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include "main.h"
#include "../fpga_io/fpga_io.h"
#include "../vel_ctrl/vel_ctrl.h"
#include "../pos_ctrl/pos_ctrl.h"
#include "../../Bsp/bsp_usart/bsp_usart.h"
#include "../app_task/app_task.h"
#include "../../Bsp/bsp_util/bsp_util.h"
#include "turntable_wire.h"
#include "turntable_binary_app.h"
#include "ins_receiver.h"

/* TT_BINARY_PROTOCOL=1：RS422_1使用115200、32字节控制、44字节反馈及D0~D3。
 * 本文件的CONSOLE/JustFloat代码仅用于宏为0的旧协议构建。
 * 新协议的增量解析、队列与反馈调度见turntable_binary_app.c。 */

static void Stream_1msIsr(void);                /* 1kHz STREAM流帧（定义见下） */

static uint8_t s_vel_mode = 1u;                 /* 闭环对象：1=速度(VSEL) 0=位置(PSEL) */

void Function_Init(void)
{
    /* 各业务功能当前无额外初始化；需要时在此扩展（基础外设已由
     * App_Task_Init就绪：FPGA_IO、串口收发、TIM1 1ms节拍）。 */

    /* 使能DWT周期计数器（480MHz，分辨率约2.1ns）：供调试器观测及后续
     * 耗时统计扩展；当前固件不再输出[ISR]统计文本。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* 速度闭环模块初始化（默认PID参数+DAC2置0V）。 */
    VelCtrl_Init();
    VelCtrl_InitAxis(0u);

    /* 位置闭环模块初始化（运动规划+速度级联+可选微步+POSSTAT）。 */
    PosCtrl_Init();
    PosCtrl_InitAxis(0u);
    Binary_Init();
}

/*=============================================================================
 * 1ms中断业务入口（仅TIM1 1ms中断内调用）
 *
 * 运行期全部FPGA寄存器（FMC）读写集中在本路径执行的
 * FPGA_IO_1msIsrService()内：
 *   编码器快照读取、DIN电平/边沿刷新、DOUT安全态与GLOBAL_ERROR周期监视、
 *   DOUT实际值同拍回读、DAC实际值低频回读、主循环写请求（DAC_Set/DOUT_Set/DOUT_Enable
 *   提交）代为执行、三路DAC周期写。
 * 主循环通过fpga_io的Get类接口读取本路径刷新的缓存，通过Set类接口提交
 * 写请求，自身不做任何FMC访问。
 * 后续ISR级业务在此按序扩展，须保持非阻塞、无printf/RTT。
 *============================================================================*/
/*20261003用逻辑分析仪实测LED_1高电平时间3us左右*/
void Function_1msIsr(void)
{
    /* 用 LED_1 引脚脉宽测量本函数执行时间：置高→处理→置低，高电平脉宽
     * 即总耗时（示波器/逻辑分析仪接LED_1/PE3观察）。 */
    HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, GPIO_PIN_SET);

    /* FPGA数据交互：中断内FMC读写与数据获取（唯一FMC访问点）。 */
    FPGA_IO_1msIsrService();

#if TT_BINARY_PROTOCOL
    Binary_BeforeControlAxes();
    {
        uint8_t axis;
        for (axis = 0u; axis <= 2u; axis += 2u) {
            VelCtrl_Status_t vc;
            PosCtrl_PrepareOutputAxis(axis,(Binary_VelocityMode(axis)==0u)?1u:0u);
            VelCtrl_1msIsrAxis(axis);
            VelCtrl_GetStatusAxis(axis, &vc);
            PosCtrl_1msIsrAxis(axis, (Binary_VelocityMode(axis) == 0u && vc.enabled) ? 1u : 0u);
        }
    }
    /* 两轴DAC影子均已就绪，同步触发SPI发送，消除≤1ms异步自动刷新延迟。 */
    FPGA_IO_DAC_CommitIsr((uint8_t)((1u << 0) | (1u << 2)));
    Binary_AfterControlAxes();
#else

    /* 速度闭环：本拍编码器缓存已刷新，测速+PID+直写DAC2影子。 */
    VelCtrl_1msIsr();

    /* 位置闭环（位置模式且使能时激活）：规划及跟踪修正生成下一拍速度指令，
     * 微步段旁路内环同拍覆写DAC2。 */
    {
        uint8_t pos_active = (s_vel_mode == 0u) ? 1u : 0u;
        VelCtrl_Status_t vc;

        if (pos_active != 0u) {
            VelCtrl_GetStatus(&vc);
            pos_active = (vc.enabled != 0u) ? 1u : 0u;
        }
        PosCtrl_1msIsr(pos_active);
    }
    FPGA_IO_DAC_CommitIsr((uint8_t)(1u << 2));

    /* 1kHz STREAM遥测：数据取自本拍刚刷新的编码器/闭环状态缓存。 */
    Stream_1msIsr();
#endif

    HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, GPIO_PIN_RESET);
}

/*=============================================================================
 * 1kHz STREAM 遥测（RS422_1/USART1，VOFA+ JustFloat兼容帧）
 *
 * 帧格式（44字节，1ms一帧）：
 *   ch0~ch2 三路编码器角度(float，°)
 *   ch3     帧计数(float，0x00FFFFFF回绕，上位机据此检测丢帧)
 *   ch4     DIN电平(bit5:0)
 *   ch5     速度闭环目标（斜坡后，°/s）
 *   ch6     速度闭环实际速度（滤波后，°/s）
 *   ch7     速度闭环输出电压（V）
 *   ch8     位置闭环目标（°，=用户PSEL设定值，恒定；实际位置看ch2）
 *   ch9     编码器CH2错误帧计数（FPGA累计CRC/帧错误，0xFFFF饱和，累计值）
 *   + 帧尾 00 00 80 7F
 * 使能/停止：$set,STREAM,1 / $set,STREAM,0（上电默认停止）。
 * 数据来源：Function_1msIsr内本拍刚刷新的缓存，零额外FMC访问。
 * 发送为"忙则丢帧"语义（Uart_send忙丢弃）：流帧44B@921600仅占0.48ms，
 * 与命令应答争用时个别流帧被丢（帧计数可见）；流开启期间[ENC]每秒文本
 * 上报自动抑制，避免长时间占用发送缓冲造成连续丢帧。
 *============================================================================*/
#define STREAM_CH_NUM     10u
#define STREAM_FRAME_LEN  (STREAM_CH_NUM * 4u + 4u)     /* 44字节 */

static uint8_t  s_stream_en;                    /* 1=流输出开启 */
static uint32_t s_stream_cnt;                   /* 帧计数（回绕检测用） */
static uint8_t  s_stream_frame[STREAM_FRAME_LEN] __attribute__((aligned(4)));

/* CONSOLE应答mailbox（时隙化调度）：主循环Console_Reply只投递——PRIMASK
 * 临界区内拷贝文本+置flag，立即返回，不碰TX、不忙等；Stream_1msIsr每拍
 * 优先消费，应答占用当拍流帧时隙发出，与流帧互斥使用TX。收益：
 *   a.消除主循环直发与1ms中断的TX争抢及"查空闲→启动"竞态窗口；
 *   b.主循环零阻塞（原忙等≤3ms删除）；
 *   c.应答零丢失（TX仍忙时流帧同样让行，应答留到下拍）。
 * 代价：每条短应答损失1帧流数据，长应答（≤208B≈2.3ms）跨拍合计约3帧，
 * 均经ch3帧计数在上位机可见、确定可预期。 */
static char     s_reply_buf[USART_MAX_SEND_LEN];
static uint16_t s_reply_len;
static volatile uint8_t s_reply_flag;           /* 1=有应答待发（仅ISR清零） */

/* 仅1ms中断上下文调用。 */
static void Stream_1msIsr(void)
{
    /* 每路位置位数（与Enc_Report_1s一致：CH0方位/CH2横滚=25位，CH1=24位）。 */
    static const uint8_t enc_bits[3] = { 25u, 24u, 25u };
    float *pf = (float *)s_stream_frame;
    uint8_t ch;

    /* 应答优先占用本拍时隙（见s_reply_buf处注释）；TX仍忙（上一条长
     * 应答未发完）时本拍流帧同样让行，应答留到下拍，保证应答必达。
     * 流关闭时也应答照发（分支在stream使能检查之前）。 */
    if (s_reply_flag != 0u) {
        if (!Uart_tx_busy(UART_DEBUG_PORT)) {
            s_reply_flag = 0u;
            Uart_send(UART_DEBUG_PORT, (uint8_t *)s_reply_buf, s_reply_len);
        }
        return;
    }

    if (s_stream_en == 0u) {
        return;
    }
    for (ch = 0u; ch < 3u; ch++) {
        const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(ch);
        /* 角度(°)：定点换算后转float。float32在360°附近ULP约4e-5°，
         * 对显示用曲线足够（原始分辨率1.07e-5°/LSB）。 */
        pf[ch] = (float)((double)e->position * 360.0 /
                         (double)((uint64_t)1u << enc_bits[ch]));
    }
    pf[3] = (float)(s_stream_cnt++ & 0x00FFFFFFu);   /* 2^24内float精确 */
    pf[4] = (float)FPGA_IO_DIN_Level();

    /* 闭环观测量（ch5~ch8）：ch7输出电压按当前模式取对应环的输出。 */
    {
        VelCtrl_Status_t vc;
        PosCtrl_Status_t pc;

        VelCtrl_GetStatus(&vc);
        PosCtrl_GetStatus(&pc);
			
        pf[5] = vc.target_ramp;
        pf[6] = vc.vel_dps;
        pf[7] = FPGA_IO_DAC_Voltage(2u, (s_vel_mode != 0u) ? vc.out_v : pc.out_v);
        pf[8] = pc.target;
        pf[9] = (float)FPGA_IO_ENC_Data(2u)->error_count;
    }

    s_stream_frame[STREAM_CH_NUM * 4u + 0u] = 0x00u; /* JustFloat帧尾 */
    s_stream_frame[STREAM_CH_NUM * 4u + 1u] = 0x00u;
    s_stream_frame[STREAM_CH_NUM * 4u + 2u] = 0x80u;
    s_stream_frame[STREAM_CH_NUM * 4u + 3u] = 0x7Fu;

    Uart_send(UART_DEBUG_PORT, s_stream_frame, STREAM_FRAME_LEN);
}

/*=============================================================================
 * CONSOLE 命令服务（主循环；RS422_1收ASCII命令，文本应答）
 *
 * 命令集：
 *   $set,STREAM,1|$set,STREAM,0   1kHz遥测流开关
 *   $set,MODE,VEL|POS|STOP        闭环对象选择（速度环/位置环/停机）
 *   $set,VSEL,<dps>               速度环目标（±2000°/s，带斜坡软起；自动切速度模式）
 *   $set,PSEL,<deg>               最终位置目标（[0,360)最短路径；自动切位置模式）
 *   $set,PVMAX,<dps>             位置模式最大运行速度[0.001,2000]，不切模式
 *   $set,PACC,<dps2>             位置模式加速度[0.001,100000]，不切模式
 *   $set,PDEC,<dps2>             位置模式减速度[0.001,100000]，不切模式
 *   $set,PJERK,<dps3>            位置模式jerk[0.001,10000000]，不切模式
 *   $get,PMOTION                 运动参数及规划状态查询
 *   $set,ENABLE,1|$set,ENABLE,0   驱动器使能（0V等2拍→PC10）/停机
 *   $set,PIDV,<kp>,<ki>[,<kd>]    速度环PID在线整定（kd省略=0）
 *   $set,PIDP,<kp>,<ki>[,<kd>]    规划位置跟踪P/预留I/速度偏差阻尼D
 *   $set,STOP|$set,ESTOP          停机/急停（目标清零+立即停机）
 *   $get,STATUS                   状态行（uptime/stream/mode/闭环/位置）
 *   $get,POSSTAT|$set,POSCLR,1    位置到位残差统计（16次环形）/清零
 * 应答：OK\r\n / ERR,1,PARAM / ERR,2,MODE / ERR,9,UNKNOWN_CMD。
 * 应答经mailbox由1ms中断时隙化发送（见s_reply_buf注释）：主循环只投递
 * 不碰TX，应答占用下一个流帧时隙，与流帧互斥、零丢失、主循环零阻塞。
 *============================================================================*/
static void Console_Reply(const char *text)
{
    uint32_t primask;
    uint16_t n = (uint16_t)strlen(text);

    if (n == 0u) {
        return;
    }
    if (n > USART_MAX_SEND_LEN) {
        n = USART_MAX_SEND_LEN;                 /* 与Uart_send截断口径一致 */
    }
    /* 临界区拷贝+置flag：防止ISR读到半条应答；__DMB保证数据先于flag可见 */
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(s_reply_buf, text, n);
    __DMB();
    s_reply_len = n;
    s_reply_flag = 1u;
    __set_PRIMASK(primask);
}

/* 新运动命令必须恰好一个有限数值；拒绝空值、NaN/Inf及尾随垃圾参数。 */
static int Console_ParseFloat(const char *text, float *value)
{
    char *end;
    float v = strtof(text, &end);
    if (end == text || !isfinite(v)) return 0;
    while (isspace((unsigned char)*end)) end++;
    if (*end != '\0') return 0;
    *value = v;
    return 1;
}

static void Console_Parse(char *cmd)
{
    if (strcmp(cmd, "$set,STREAM,1") == 0) {
        s_stream_en = 1u;
        Console_Reply("OK\r\n");
    }
    else if (strcmp(cmd, "$set,STREAM,0") == 0) {
        s_stream_en = 0u;
        s_stream_cnt = 0u;
        Console_Reply("OK\r\n");
    }
    else if (strncmp(cmd, "$set,VSEL,", 10u) == 0) {
        float v;

        if (Console_ParseFloat(cmd + 10, &v) && VelCtrl_SetTarget(v) == 0) {
            s_vel_mode = 1u;                    /* VSEL自动切速度模式 */
            Console_Reply("OK\r\n");
        } else {
            Console_Reply("ERR,1,PARAM\r\n");
        }
    }
    else if (strncmp(cmd, "$set,PVMAX,", 11u) == 0 ||
             strncmp(cmd, "$set,PACC,", 10u) == 0 ||
             strncmp(cmd, "$set,PDEC,", 10u) == 0 ||
             strncmp(cmd, "$set,PJERK,", 11u) == 0) {
        float v;
        int rc = -1;
        uint8_t is_vmax = (strncmp(cmd, "$set,PVMAX,", 11u) == 0) ? 1u : 0u;
        uint8_t is_jerk = (strncmp(cmd, "$set,PJERK,", 11u) == 0) ? 1u : 0u;
        if (Console_ParseFloat(cmd + ((is_vmax != 0u || is_jerk != 0u) ? 11u : 10u), &v)) {
            if (is_vmax != 0u) rc = PosCtrl_SetVMax(v);
            else if (strncmp(cmd, "$set,PACC,", 10u) == 0) rc = PosCtrl_SetAcc(v);
            else if (strncmp(cmd, "$set,PDEC,", 10u) == 0) rc = PosCtrl_SetDec(v);
            else rc = PosCtrl_SetJerk(v);
        }
        /* 参数命令不改变模式、不使能电机；非法值保留原参数。 */
        Console_Reply((rc == 0) ? "OK\r\n" : "ERR,1,PARAM\r\n");
    }
    else if (strcmp(cmd, "$get,PMOTION") == 0) {
        static char line[208];
        PosCtrl_Status_t pc;
        PosCtrl_GetStatus(&pc);
        (void)snprintf(line, sizeof(line),
                       "PMOT,vmax=%.4f,acc=%.4f,dec=%.4f,jerk=%.4f,ref=%.5f,"
                       "rvel=%.4f,busy=%u,micro=%u,zone=%u\r\n",
                       pc.vmax, pc.acc, pc.dec, pc.jerk, pc.ref_pos, pc.ref_vel,
                       pc.profile_busy, (unsigned)POS_CTRL_MICRO_ENABLE, pc.zone);
        Console_Reply(line);
    }
    else if (strncmp(cmd, "$set,PSEL,", 10u) == 0) {
        float v;

        if (Console_ParseFloat(cmd + 10, &v)) {
            PosCtrl_SetTargetPos(v);
            s_vel_mode = 0u;                    /* PSEL自动切位置模式 */
            Console_Reply("OK\r\n");
        } else {
            Console_Reply("ERR,1,PARAM\r\n");
        }
    }
    else if (strncmp(cmd, "$set,PIDP,", 10u) == 0) {
        float kp, ki, kd;

        if (sscanf(cmd + 10, "%f,%f,%f", &kp, &ki, &kd) == 3) {
            Console_Reply((PosCtrl_SetPidP(kp, ki, kd) == 0)
                          ? "OK\r\n" : "ERR,1,PARAM\r\n");
        } else if (sscanf(cmd + 10, "%f,%f", &kp, &ki) == 2) {
            Console_Reply((PosCtrl_SetPidP(kp, ki, 0.0f) == 0)
                          ? "OK\r\n" : "ERR,1,PARAM\r\n");
        } else {
            Console_Reply("ERR,1,PARAM\r\n");
        }
    }
    else if (strcmp(cmd, "$get,POSSTAT") == 0) {
        static char line[160];
        PosCtrl_PosStat_t ps;

        PosCtrl_GetPosStat(&ps);
        /* 6位小数：25位编码器1LSB=0.0000107°，4位小数(0.0001)分辨不出
         * 真实残差，会把0.00005~0.00014全部显示成+0.0001。 */
        (void)sprintf(line, "POSN,n=%u,stops=%lu,last=%+.6f,mean=%+.6f,"
                            "min=%+.6f,max=%+.6f,range=%.6f,sigma=%.6f\r\n",
                      ps.count, (unsigned long)ps.stops, ps.last, ps.mean,
                      ps.min, ps.max, ps.range, ps.sigma);
        Console_Reply(line);
    }
    else if (strcmp(cmd, "$set,POSCLR,1") == 0) {
        PosCtrl_ResetPosStat();
        Console_Reply("OK\r\n");
    }
    else if (strcmp(cmd, "$set,ENABLE,1") == 0) {
        VelCtrl_Enable(1u);
        Console_Reply("OK\r\n");
    }
    else if (strcmp(cmd, "$set,ENABLE,0") == 0) {
        VelCtrl_Enable(0u);
        Console_Reply("OK\r\n");
    }
    else if (strncmp(cmd, "$set,PIDV,", 10u) == 0) {
        float kp, ki, kd;

        if (sscanf(cmd + 10, "%f,%f,%f", &kp, &ki, &kd) == 3) {
            VelCtrl_SetPid(kp, ki, kd);
            Console_Reply("OK\r\n");
        } else if (sscanf(cmd + 10, "%f,%f", &kp, &ki) == 2) {
            VelCtrl_SetPid(kp, ki, 0.0f);
            Console_Reply("OK\r\n");
        } else {
            Console_Reply("ERR,1,PARAM\r\n");
        }
    }
    else if (strncmp(cmd, "$set,MODE,", 10u) == 0) {
        /* 闭环对象选择：VEL=速度环(VSEL目标) POS=位置环(PSEL目标)
         * STOP=停机；OPEN未实现回ERR,2。切换时速度目标清零防残转 */
        const char *m = cmd + 10;

        if (strcmp(m, "STOP") == 0) {
            VelCtrl_SetTarget(0.0f);
            VelCtrl_Enable(0u);
            Console_Reply("OK\r\n");
        } else if (strcmp(m, "VEL") == 0) {
            VelCtrl_SetTarget(0.0f);
            VelCtrl_ResetIntegrator();      /* 清位置模式期间内环积分离残量 */
            s_vel_mode = 1u;
            Console_Reply("OK\r\n");
        } else if (strcmp(m, "POS") == 0) {
            VelCtrl_SetTarget(0.0f);
            s_vel_mode = 0u;
            Console_Reply("OK\r\n");
        } else {
            Console_Reply("ERR,2,MODE\r\n");
        }
    }
    else if (strcmp(cmd, "$set,ESTOP") == 0) {
        /* 急停：目标清零+立即停机（0V+PC10拉低） */
        VelCtrl_SetTarget(0.0f);
        VelCtrl_Enable(0u);
        Console_Reply("OK\r\n");
    }
    else if (strcmp(cmd, "$set,STOP") == 0) {
        VelCtrl_SetTarget(0.0f);
        VelCtrl_Enable(0u);
        Console_Reply("OK\r\n");
    }
    else if (strcmp(cmd, "$get,STATUS") == 0) {
        static char line[176];
        VelCtrl_Status_t vc;
        PosCtrl_Status_t pc;

        VelCtrl_GetStatus(&vc);
        PosCtrl_GetStatus(&pc);
        (void)sprintf(line, "STA,uptime=%lus,stream=%u,mode=%s,en=%u,"
                            "tgt=%.1f,vel=%.2f,out=%.3f,wd=%u,"
                            "ptgt=%.2f,perr=%+.6f,inp=%u,cnt=%lu\r\n",
                      (unsigned long)(HAL_GetTick() / 1000u),
                      s_stream_en, (s_vel_mode != 0u) ? "VEL" : "POS",
                      vc.enabled, vc.target_set, vc.vel_dps,
                      FPGA_IO_DAC_Voltage(2u, vc.out_v), vc.watchdog,
                      pc.target, pc.err, pc.in_position,
                      (unsigned long)s_stream_cnt);
        Console_Reply(line);
    }
    else {
        Console_Reply("ERR,9,UNKNOWN_CMD\r\n");
    }
}

/* CONSOLE命令服务：取一帧、去CR/LF、解析。主循环每圈调用。 */
static void Console_Service(void)
{
    static uint8_t buf[USART_MAX_SEND_LEN + 1u];
    uint16_t len;
    char *p;

    len = Uart_rxData_get(UART_DEBUG_PORT, buf, USART_MAX_SEND_LEN);
    if (len == 0u) {
        return;
    }
    buf[len] = '\0';
    for (p = (char *)buf; *p != '\0'; p++) {
        if (*p == '\r' || *p == '\n') {
            *p = '\0';
        }
    }
    if (buf[0] == '\0') {
        return;
    }
    Console_Parse((char *)buf);
}

/*=============================================================================
 * 编码器数据每秒上报（RS422_1/USART1，DMA发送）
 *
 * 3路编码器数据的获取在TIM1 1ms中断内完成：Function_1msIsr()编排的
 * FPGA_IO_1msIsrService()每1ms把FPGA自动采集的最新位置快照（含样本
 * 序号/状态/错误计数/在线标志）搬入驱动内部缓存。本函数每1秒读取一次
 * 缓存，组装一行文本经RS422_1（USART1）以DMA方式发送：
 *   [ENC] ch0 pos=0x... ang=... seq=... st=0x... err=... on=... | ch1 ... | ch2 ...
 *
 * 注意：
 * 1. 文本用标准库sprintf组帧 + Uart_send（DMA直发），不经printf/RTT；
 * 2. 发送前检查Uart_tx_busy：上次未发完则丢弃本帧，避免覆盖DMA发送缓存；
 * 3. 角度换算按每路位置位数（须与FPGA编码器实际配置一致）：
 *    CH0方位/CH2横滚=EnDat2.2 25位，CH1=MP35 BiSS-C 24位；
 *    若运行中用FPGA_IO_ENC_Config()改过位数，这里需同步更新。
 *============================================================================*/
static void Enc_Report_1s(void)
{
    /* 每路位置位数（决定单圈0~360°换算）。 */
    static const uint8_t enc_deg_bits[3] = { 25u, 24u, 25u };
    static char buf[288];
    uint8_t ch;
    int len;

    /* STREAM流开启期间抑制文本上报：288字节文本占3.1ms发送时间，
     * 会顶掉连续3个流帧（帧计数可见缺口）。 */
    if (s_stream_en != 0u) return;

    /* 上次发送未完成则丢弃本帧，避免覆盖调试口 DMA 发送缓存。 */
    if (Uart_tx_busy(UART_DEBUG_PORT)) return;

    len = sprintf(buf, "[ENC] ");
    for (ch = 0u; ch < 3u; ch++) {
        const FPGA_IO_Enc_t *e = FPGA_IO_ENC_Data(ch);
        /* 实际角度（0~360.000°，分辨率0.001°）：定点整数换算避免依赖
         * 浮点printf，deg_milli = position / 2^bits * 360000。 */
        uint32_t deg_milli = (uint32_t)(((uint64_t)e->position * 360000ull) >> enc_deg_bits[ch]);
        /* 每路输出：位置32位十六进制、实际角度、样本序号、状态、错误计数、在线标志。 */
        len += sprintf(buf + len, "ch%u pos=0x%08lX ang=%lu.%03lu seq=%u st=0x%04X err=%u on=%u",
                       ch, (unsigned long)e->position,
                       (unsigned long)(deg_milli / 1000u), (unsigned long)(deg_milli % 1000u),
                       e->sample_seq, e->status, e->error_count, e->online);
        if (ch < 2u) len += sprintf(buf + len, " | ");
    }
    len += sprintf(buf + len, "\r\n");

    /* DMA发送到调试口（RS422_2 / USART6）。 */
    Uart_send(UART_DEBUG_PORT, (uint8_t *)buf, (uint16_t)len);
}

void Function_Task(void)
{
#if TT_BINARY_PROTOCOL
    Binary_Task();
    Binary_PersistenceTask();
#else
    static uint32_t enc_report_timer = 0;

    /* CONSOLE命令服务：串口1命令解析与应答（每圈）。 */
    Console_Service();

    /* 每1秒经RS422_1（USART1）上报3路编码器数据（流开启时自动抑制）。 */
    if (BSP_TimerCheck(&enc_report_timer, 1000)) {
        Enc_Report_1s();
    }
#endif

#if TT_INS_RS422_3_RX
    /* DMA/IDLE chunks can start or end anywhere in an INS frame.
     * Keep parsing and Euler sinf/cosf/tanf projection in the preemptible
     * foreground loop so TIM1 priority-0 ISR stays lean for USART1 host I/O. */
    static uint32_t lastPollMs;
    static uint8_t discardBacklog;
    const uint32_t pollMs = App_Timer1_GetTick();
    if (pollMs - lastPollMs >= 10u) {
        /* Do not timestamp bytes buffered during a foreground stall as fresh. */
        discardBacklog = 1u;
        g_ins_receiver.buffered = 0u;
    }
    lastPollMs = pollMs;
    uint8_t insBytes[128];
    const uint16_t insLength = Uart_rxData_get(UART_RS422_3, insBytes, sizeof(insBytes));
    if (discardBacklog) {
        if (insLength == 0u) discardBacklog = 0u;
    } else if (insLength != 0u) {
        const uint32_t previousFrames = g_ins_receiver.frames;
        const uint8_t previousSequence = g_ins_receiver.latest.sequence;
        InsReceiver_Feed(&g_ins_receiver, insBytes, insLength, pollMs);
        Binary_UpdateInsLinkStats(g_ins_receiver.frames, g_ins_receiver.checksumErrors,
                                  g_ins_receiver.sequenceGaps, g_ins_receiver.duplicates);
        if (g_ins_receiver.frames != 0u &&
            (previousFrames == 0u || previousSequence != g_ins_receiver.latest.sequence)) {
            Binary_UpdateInsFrame(g_ins_receiver.latest.rollDeg, g_ins_receiver.latest.pitchDeg,
                                  g_ins_receiver.latest.gyroDps, g_ins_receiver.latest.status,
                                  g_ins_receiver.latest.sequence, g_ins_receiver.lastSampleMs);
        }
    }
#endif
}
