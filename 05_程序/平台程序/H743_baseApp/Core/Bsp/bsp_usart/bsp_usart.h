/**
 ******************************************************************************
 * @file           : bsp_usart.h
 * @brief          : 板级串口收发驱动（循环DMA + HT/TC/IDLE 中断 + 接收块队列）
 ******************************************************************************
 * 本工程共使用7路串口，均已由CubeMX完成HAL初始化（含DMA收发）：
 *   Uart1 -> USART1（RS422_1：CONSOLE命令应答、1kHz STREAM遥测、[ENC]上报）
 *   Uart2 -> USART2
 *   Uart3 -> USART3
 *   Uart4 -> UART4
 *   Uart5 -> UART5
 *   Uart6 -> USART6
 *   Uart7 -> UART7
 *
 * 缓冲大小（bsp_fifo.h）：
 *   接收DMA缓存         QUEUE1_BUF_NUM
 *   单帧最大字节数       QUEUE2_BUF_LEN
 *   帧队列最大帧数       QUEUE2_BUF_NUM
 *   发送帧最大字节数      USART_MAX_SEND_LEN（bsp_usart.h）
 ******************************************************************************
 */

#ifndef __BSP_USART_H
#define __BSP_USART_H

#include "stdint.h"

#define USART_MAX_SEND_LEN 300      // 发送帧最大字节数

/* 对外串口枚举：成员顺序即发送缓存 m_UartData 的下标，新增串口按序追加 */
typedef enum EUartType
{
    Uart1 = 0,      /* USART1 */
    Uart2,          /* USART2 */
    Uart3,          /* USART3 */
    Uart4,          /* UART4  */
    Uart5,          /* UART5  */
    Uart6,          /* USART6 */
    Uart7,          /* UART7  */
    Uart_Number,    /* 串口总数（自动=7），勿手动赋值 */

} UartType;

//-----------------------------------------------------------------------
/* 开机后仅调用1次：初始化7路串口的接收队列并启动DMA接收、使能IDLE中断 */
void Uart_TxRx_init(void);
/* DMA方式发送，bufLen超过USART_MAX_SEND_LEN时截断；上次未发完则本次丢弃 */
void Uart_send(UartType uartType, uint8_t *buf, uint16_t bufLen);
/* 返回1表示DMA已启动；忙或启动失败返回0，由调用者决定是否重试。 */
uint8_t Uart_try_send(UartType uartType, const uint8_t *buf, uint16_t bufLen);
/* 发送DMA状态：1=忙（上次发送未完成），0=空闲 */
uint8_t Uart_tx_busy(UartType uartType);
/* 读取接收块，最多maxBufLen字节；未读尾部留到下次，0表示暂无数据。
 * HT/TC/IDLE只划分传输块，业务协议必须允许跨块增量解析。 */
uint16_t Uart_rxData_get(UartType uartType, uint8_t *buf, uint16_t maxBufLen);
/* 主动从循环DMA接收缓存提取已到达字节入队（内部关中断互斥，可在TIM1控制中断调用，
 * 无需等待UART IDLE即可立即获取已收完的惯导帧）。 */
void Uart_rxPoll(UartType uartType);
/* 在发送空闲时动态切换指定串口波特率（用于 RS422-1 在 115200 与 921600 之间切换）。 */
void Uart_SetBaudRate(UartType uartType, uint32_t baudRate);

#endif /* __BSP_USART_H */
