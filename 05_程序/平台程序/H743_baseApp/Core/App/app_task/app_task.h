#ifndef __APP_TASK_H__
#define __APP_TASK_H__

#include <stdint.h>

/*=============================================================================
 * H743自身串口与硬件RS422/RS232标号对应关系：
 *   串口1 -> RS422_1 -> Uart1（USART1）
 *   串口6 -> RS422_2 -> Uart6（USART6）
 *   串口4 -> RS422_3 -> Uart4（UART4）
 *   串口3 -> RS232_1 -> Uart3（USART3）
 *   串口5 -> RS232_2 -> Uart5（UART5）
 * Uart7硬件上备用。
 * 应用代码一律使用RS422/RS232宏选择串口，避免混淆。
 *============================================================================*/
#define UART_RS422_1   Uart1      /* RS422_1 -> 自身串口1（USART1，921600，1kHz EB 90 31 记录帧 + 1Hz AA AA DD） */
#define UART_RS422_2   Uart6      /* RS422_2 -> 自身串口6（USART6，460800，调试上位机） */
#define UART_RS422_3   Uart4      /* RS422_3 -> 自身串口4（UART4，460800，惯导 RX 1kHz / TX 100Hz AA AA DD） */
#define UART_RS232_1   Uart3      /* RS232_1 -> 自身串口3（USART3） */
#define UART_RS232_2   Uart5      /* RS232_2 -> 自身串口5（UART5） */

/* 系统数据口逻辑角色映射（符合《稳定平台用控制板数据口配置说明》） */
#ifndef UART_DEBUG_PORT
#define UART_DEBUG_PORT      UART_RS422_2
#endif
#ifndef UART_NET_STATUS_PORT
#define UART_NET_STATUS_PORT UART_RS422_1
#endif
#ifndef UART_INS_STATUS_PORT
#define UART_INS_STATUS_PORT UART_RS422_3
#endif

/* 旧名称保留兼容 */
#define UART_HW_1      UART_RS422_1
#define UART_HW_2      UART_RS422_2

/* 初始化应用基础状态（FPGA复位释放与就绪等待）。 */
void App_Task_Init(void);
/* 由主循环反复调用，用户业务调度入口。 */
void App_Task(void);
/* 仅由主循环发布任务进展，供TIM1的看门狗检查使用。 */
void App_Watchdog_ReportMainProgress(void);

/* TIM1 1ms节拍：自HAL_TIM_Base_Start_IT起累计的毫秒数。 */
uint32_t App_Timer1_GetTick(void);
/* 取走并清除1ms事件标志（合并语义），返回1表示期间至少发生过一次更新。 */
uint8_t App_Timer1_Take1msEvent(void);

#endif
