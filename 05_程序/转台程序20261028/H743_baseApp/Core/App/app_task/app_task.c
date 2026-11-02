/*=============================================================================
 * 应用任务骨架
 *
 * 本文件仅保留 App_Task_Init / App_Task 两个入口函数，是应用层的
 * 初始化链与调度中心，不含具体业务实现：
 * - App_Task_Init 负责FPGA复位释放、FPGA_IO初始化、串口收发初始化，
 *   启动TIM1 1ms节拍中断（回调内FPGA_IO_1msService刷新驱动缓存），
 *   并调用Function_Init()完成业务功能初始化；
 * - App_Task 由main的while(1)反复调用：消费1ms事件 → 功能模块调度
 *   （Function_Task） → 每秒系统心跳（LED_RUN翻转）。
 *
 * 业务功能函数统一放在../function模块（编码器上报等）；新增业务时在
 * function.c实现并在Function_Task()中按周期调度，保持本文件流程清晰。
 * demo阶段的应用功能（串口回显、$set命令解析、编码器调试打印、节拍
 * 自检）已于2026-10-02移除，底层接口保持可用。
 *============================================================================*/
#include "app_task.h"
#include "stm32h7xx.h"
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "../fpga_io/fpga_io.h"
#include "../function/function.h"
#include "../../Bsp/bsp_usart/bsp_usart.h"
#include "../../Bsp/bsp_util/bsp_util.h"

/*=============================================================================
 * TIM1 1ms节拍中断
 *
 * TIM1由MX_TIM1_Init()配置为1ms产生一次更新事件（APB2定时器时钟240MHz，
 * PSC=239分频到1MHz，ARR=999即1000个计数），在App_Task_Init()中启动更新
 * 中断。回调内只做毫秒计数、事件置位和Function_1msIsr()（1ms中断业务
 * 入口：运行期全部FMC访问集中在其调用的FPGA_IO_1msIsrService()内完成），
 * 禁止在回调中做printf/阻塞/命令解析等非确定性操作。
 * 业务代码通过App_Timer1_GetTick()读取毫秒计数，或在主循环App_Task()中
 * 用App_Timer1_Take1msEvent()消费1ms事件标志；需要新增周期处理时在回调
 * 中只做置标志，把实际处理放到主循环任务里。
 *============================================================================*/
static volatile uint32_t timer1_ms_ticks;
static volatile uint8_t timer1_1ms_event;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        timer1_ms_ticks++;
        timer1_1ms_event = 1u;

        Function_1msIsr();
    }
}

uint32_t App_Timer1_GetTick(void)
{
    return timer1_ms_ticks;
}

uint8_t App_Timer1_Take1msEvent(void)
{
    /*
     * 事件标志采用“至少一次”合并语义：取走与再次置位竞争时最多把两次
     * 事件合并为一次，不会多报，适合做周期节拍触发。
     */
    uint8_t event = timer1_1ms_event;
    timer1_1ms_event = 0u;
    return event;
}

void App_Task_Init(void)
{
    int fpga_err;

    /* FPGA配置完成后再释放AB20复位，避免FMC首次访问早于FPGA逻辑就绪。 */
    HAL_Delay(500);
    HAL_GPIO_WritePin(FPGA_RESET_GPIO_Port, FPGA_RESET_Pin, GPIO_PIN_SET);
    HAL_Delay(500);

    /*
     * FPGA数据交互模块：内部完成就绪等待(500ms超时)、身份/版本校验，并按
     * 安全顺序初始化DOUT/DIN/DAC/ENC四类功能（详见docs/fpga_io设计方案）。
     * 返回值非0时按bit定位失败阶段，失败功能保持FPGA安全态。
     */
    fpga_err = FPGA_IO_Init();
    /* Driver latches the error and inhibits FMC/DAC writes. Keep the motor
     * disabled but retain UART and the timer for fault telemetry. */
    if (fpga_err != 0) {
        HAL_GPIO_WritePin(F_OUTER_ENABLE_OUT_GPIO_Port,
                          F_OUTER_ENABLE_OUT_Pin, GPIO_PIN_RESET);
    }

    /* 初始化串口收发（DMA接收 + IDLE成帧），详见Bsp/bsp_usart */
    Uart_TxRx_init();

    /* 业务功能模块初始化（闭环模块等），详见App/function。 */
    Function_Init();

    /* 基础与各模块初始化全部完成后，最后启动TIM1 1ms节拍中断。 */
    HAL_TIM_Base_Start_IT(&htim1);
}

void App_Task(void)
{
    static uint32_t run_timer = 0;

    /* ① TIM1 1ms事件消费点：编码器快照等数据已由定时器回调的
     * FPGA_IO_1msService刷新进驱动缓存，此处供后续需要1ms周期
     * 处理的业务使用。 */
    if (App_Timer1_Take1msEvent()) {

    }
		//现在是CH2通道可以正常采集了，但是采集的是横滚轴。我们现在需要调试的方位轴也就是CH0，所以需要配置CH0,配置方式和CH2一样。
    /* ② 功能模块周期调度：编码器每秒上报等业务功能，详见App/function。 */
    Function_Task();

    /* ③ 每1秒系统心跳：翻转运行指示灯。 */
    if (BSP_TimerCheck(&run_timer, 1000)) {
        HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
    }
}
