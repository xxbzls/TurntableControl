/**
 ******************************************************************************
 * @file           : bsp_usart.c
 * @brief          : 板级串口收发驱动（DMA发送 + DMA接收 + IDLE中断成帧 + 帧队列）
 ******************************************************************************
 * 本工程7路串口（USART1/2/3/6、UART4/5/7）已由CubeMX完成HAL与DMA初始化，
 * 本模块通过资源表 m_huart/m_uart/m_txDma/m_rxDma 统一管理：
 *   接收：上电启动一次DMA接收，IDLE空闲中断里取走整帧入队后重启DMA；
 *   发送：Uart_send 把数据拷入静态发送缓存后直接启动DMA；
 *   printf 不走本模块：本工程已移除 printf/RTT 调试输出，业务文本统一用
 *   sprintf 组帧后经 Uart_send 发送。
 *
 * 注意：CubeMX 未使能 UART 全局中断，Uart_TxRx_init 中统一补齐
 *       IDLE中断使能与NVIC配置。
 ******************************************************************************
 */

/* 包含自定义头文件 */
#include <string.h>
#include "bsp_usart.h"
#include "usart.h"
#include "../bsp_fifo/bsp_fifo.h"

/* DMA句柄定义在usart.c，usart.h未导出，这里补充声明 */
extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart3_tx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_uart4_tx;
extern DMA_HandleTypeDef hdma_uart4_rx;
extern DMA_HandleTypeDef hdma_uart5_tx;
extern DMA_HandleTypeDef hdma_uart5_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_uart7_tx;
extern DMA_HandleTypeDef hdma_uart7_rx;

/* 7路串口资源表，下标即 UartType 枚举值 */
static UART_HandleTypeDef * const m_huart[Uart_Number] = {
    &huart1, &huart2, &huart3, &huart4, &huart5, &huart6, &huart7
};
static USART_TypeDef * const m_uart[Uart_Number] = {
    USART1, USART2, USART3, UART4, UART5, USART6, UART7
};
static const IRQn_Type m_irqn[Uart_Number] = {
    USART1_IRQn, USART2_IRQn, USART3_IRQn, UART4_IRQn,
    UART5_IRQn, USART6_IRQn, UART7_IRQn
};
static DMA_HandleTypeDef * const m_txDma[Uart_Number] = {
    &hdma_usart1_tx, &hdma_usart2_tx, &hdma_usart3_tx,
    &hdma_uart4_tx, &hdma_uart5_tx, &hdma_usart6_tx, &hdma_uart7_tx
};
static DMA_HandleTypeDef * const m_rxDma[Uart_Number] = {
    &hdma_usart1_rx, &hdma_usart2_rx, &hdma_usart3_rx,
    &hdma_uart4_rx, &hdma_uart5_rx, &hdma_usart6_rx, &hdma_uart7_rx
};

/* 接收缓存与帧队列：每路独立 */
static queue1 m_rxBufQue[Uart_Number];
static queue2 m_rxFrameQue[Uart_Number];
/* 发送缓存：每路独立，供DMA搬运，Uart_send拷贝后立即返回 */
static uint8_t m_txData[Uart_Number][USART_MAX_SEND_LEN];

/* 7路串口中断统一优先级 */
#define UART_IRQ_PRIO     5

//================================================================
// Uart_tx_busy：发送DMA是否忙碌（1=忙，0=空闲）
//================================================================
uint8_t Uart_tx_busy(UartType uartType)
{
    if (uartType >= Uart_Number) return 1;
    /* 直接查DMA流使能位：HAL_DMA_Start(非IT版)无TC中断，传输完成后
       hdma->State停留在BUSY不会回写，不能作为忙判定依据 */
    return (((DMA_Stream_TypeDef *)m_txDma[uartType]->Instance)->CR & DMA_SxCR_EN) ? 1u : 0u;
}

//================================================================
// Uart_send：DMA方式发送
// 拷贝到静态缓存后启动DMA立即返回；若上次发送未完成则本次丢弃，
// 可用 Uart_tx_busy() 轮询等待。
// 【ISR安全】忙判定+缓存拷贝+DMA启动在PRIMASK临界区内原子完成，
// 主循环与1ms中断（如STREAM流帧）可并发调用同一串口，不会出现
// 缓存互踩/DMA重启动；代价是临界区最长约数百µs级的中断屏蔽
// （≤USART_MAX_SEND_LEN一次memcpy）。仍保持"忙则丢弃"语义。
//================================================================
void Uart_send(UartType uartType, uint8_t *buf, uint16_t bufLen)
{
    DMA_HandleTypeDef *hdma;
    uint32_t primask;

    if (bufLen == 0 || uartType >= Uart_Number) return;
    if (bufLen >= USART_MAX_SEND_LEN)
    {
        bufLen = USART_MAX_SEND_LEN;
    }

    /* 忙判定+拷贝+启动整体原子：防止主循环与ISR并发调用时缓存互踩 */
    primask = __get_PRIMASK();
    __disable_irq();
    if (!Uart_tx_busy(uartType))
    {
        hdma = m_txDma[uartType];
        memcpy(m_txData[uartType], buf, bufLen);

        /* HAL初始化不置位DMAT（在HAL_UART_Transmit_DMA内才置位），
           直接启动DMA流必须先使能USART的发送DMA请求，否则传输不发生 */
        SET_BIT(m_huart[uartType]->Instance->CR3, USART_CR3_DMAT);

        __HAL_DMA_CLEAR_FLAG(hdma, DMA_FLAG_TCIF0_4);
        hdma->State = HAL_DMA_STATE_READY;
        HAL_DMA_Start(hdma, (uint32_t)m_txData[uartType],
                      (uint32_t)&m_uart[uartType]->TDR, bufLen);
        /* HAL_DMA_Start内加了锁但未解锁，手动解锁以便下次调用 */
        __HAL_UNLOCK(hdma);
    }
    __set_PRIMASK(primask);
}

//================================================================
// Uart_rxData_get：取出一帧接收数据（IDLE空闲为帧结束）
// 返回帧长度，0表示无数据帧
//================================================================
uint16_t Uart_rxData_get(UartType uartType, uint8_t *buf, uint16_t maxBufLen)
{
    FIFO_SUT_TYPE frame;
    uint16_t dataLen = 0;

    if (uartType >= Uart_Number) return 0;

    if (OutQueue2(&m_rxFrameQue[uartType], &frame, QUEUE2_BUF_NUM) == 1)
    {
        /* 防止接收帧长度大于导出数组大小造成溢出 */
        dataLen = (frame.bufLen < maxBufLen) ? (uint16_t)frame.bufLen : maxBufLen;
        memcpy(buf, frame.buf, dataLen);
    }
    return dataLen;
}

//================================================================
// Uart_TxRx_init：开机后仅调用1次
// 初始化7路接收队列、使能IDLE中断与NVIC、启动DMA接收
//================================================================
void Uart_TxRx_init(void)
{
    UartType u;

    for (u = Uart1; u < Uart_Number; u++)
    {
        InitQueue1(&m_rxBufQue[u]);
        InitQueue2(&m_rxFrameQue[u]);

        /* CubeMX未使能UART全局中断，这里补齐IDLE中断与NVIC */
        __HAL_UART_ENABLE_IT(m_huart[u], UART_IT_IDLE);
        HAL_NVIC_SetPriority(m_irqn[u], UART_IRQ_PRIO, 0);
        HAL_NVIC_EnableIRQ(m_irqn[u]);

        /* 启动DMA接收；收到一帧（IDLE）后在IRQ中重启 */
        HAL_UART_Receive_DMA(m_huart[u], m_rxBufQue[u].cBuff, QUEUE1_BUF_NUM);
    }
}

//================================================================
// 内部：停止DMA接收（保留HAL语义的精简实现）
//================================================================
static HAL_StatusTypeDef HAL_UART_DMAStopRx(UART_HandleTypeDef *huart)
{
    /* 正在进行UART DMA接收时停止接收请求 */
    if ((HAL_IS_BIT_SET(huart->Instance->CR3, USART_CR3_DMAR)) &&
        (huart->RxState == HAL_UART_STATE_BUSY_RX))
    {
        CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAR);

        if (huart->hdmarx != NULL)
        {
            if (HAL_DMA_Abort(huart->hdmarx) != HAL_OK)
            {
                if (HAL_DMA_GetError(huart->hdmarx) == HAL_DMA_ERROR_TIMEOUT)
                {
                    huart->ErrorCode = HAL_UART_ERROR_DMA;
                    return HAL_TIMEOUT;
                }
            }
        }

        /* 关闭RXNE/PE/错误中断，恢复RxState为Ready */
        CLEAR_BIT(huart->Instance->CR1, (USART_CR1_RXNEIE_RXFNEIE | USART_CR1_PEIE));
        CLEAR_BIT(huart->Instance->CR3, (USART_CR3_EIE | USART_CR3_RXFTIE));
        huart->RxState = HAL_UART_STATE_READY;
    }
    return HAL_OK;
}

//================================================================
// 内部：一路串口的IDLE中断处理（成帧入队、重启DMA、清错误标志）
//================================================================
static void Uart_rxIdle_handler(UartType u)
{
    UART_HandleTypeDef *huart = m_huart[u];
    FIFO_SUT_TYPE frame;
    uint32_t isr;
    uint16_t len;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET)    /* 空闲中断 */
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStopRx(huart);
        huart->RxState = HAL_UART_STATE_READY;

        len = (uint16_t)(QUEUE1_BUF_NUM - __HAL_DMA_GET_COUNTER(m_rxDma[u]));
        if (len > 0)
        {
            if (len >= QUEUE2_BUF_LEN)
                len = QUEUE2_BUF_LEN;

            frame.bufLen = len;
            memcpy(frame.buf, m_rxBufQue[u].cBuff, len);
            InQueue2(&m_rxFrameQue[u], &frame, QUEUE2_BUF_NUM);
        }

        HAL_UART_Receive_DMA(huart, m_rxBufQue[u].cBuff, QUEUE1_BUF_NUM);
    }

    /* 溢出/噪声/帧/校验错误：清除标志，防止错误中断反复触发 */
    isr = m_uart[u]->ISR;
    if (isr & USART_ISR_ORE) SET_BIT(m_uart[u]->ICR, USART_ICR_ORECF);
    if (isr & USART_ISR_NE)  SET_BIT(m_uart[u]->ICR, USART_ICR_NECF);
    if (isr & USART_ISR_FE)  SET_BIT(m_uart[u]->ICR, USART_ICR_FECF);
    if (isr & USART_ISR_PE)  SET_BIT(m_uart[u]->ICR, USART_ICR_PECF);
}

//-----------------------------------------------------------------------------------
// 7路串口中断入口（stm32h7xx_it.c中无同名函数，此处为唯一定义）
//-----------------------------------------------------------------------------------
void USART1_IRQHandler(void) { Uart_rxIdle_handler(Uart1); }
void USART2_IRQHandler(void) { Uart_rxIdle_handler(Uart2); }
void USART3_IRQHandler(void) { Uart_rxIdle_handler(Uart3); }
void UART4_IRQHandler(void)  { Uart_rxIdle_handler(Uart4); }
void UART5_IRQHandler(void)  { Uart_rxIdle_handler(Uart5); }
void USART6_IRQHandler(void) { Uart_rxIdle_handler(Uart6); }
void UART7_IRQHandler(void)  { Uart_rxIdle_handler(Uart7); }
