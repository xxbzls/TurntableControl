/**
 ******************************************************************************
 * @file           : bsp_usart.c
 * @brief          : 板级串口收发驱动（DMA发送 + 循环DMA接收 + HT/TC/IDLE接收块队列）
 ******************************************************************************
 * 本工程7路串口（USART1/2/3/6、UART4/5/7）已由CubeMX完成HAL与DMA初始化，
 * 本模块通过资源表 m_huart/m_uart/m_txDma/m_rxDma 统一管理：
 *   接收：上电启动循环DMA，半满/全满/IDLE中断增量取走已收到的字节；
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
/* Next unread position in each circular DMA buffer; shared by DMA/UART IRQs. */
static uint16_t m_rxReadPos[Uart_Number];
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
    /* 同时检查 DMA 流使能位与 USART TC（传输完成）位：
       确保上一帧最后 1 字节停止位完全移出后再启动下一帧 DMA，
       避免连续无间隙发送导致 USB 转 422 接收端帧滑移。 */
    if (((DMA_Stream_TypeDef *)m_txDma[uartType]->Instance)->CR & DMA_SxCR_EN) return 1u;
    if ((m_uart[uartType]->ISR & USART_ISR_TC) == 0u) return 1u;
    return 0u;
}

//================================================================
// Uart_try_send：DMA方式发送，返回1表示DMA已启动
// 拷贝到静态缓存后启动DMA立即返回；若上次发送未完成则本次丢弃，
// 可用 Uart_tx_busy() 轮询等待。
// 【ISR安全】忙判定+缓存拷贝+DMA启动在PRIMASK临界区内原子完成，
// 主循环与1ms中断（如STREAM流帧）可并发调用同一串口，不会出现
// 缓存互踩/DMA重启动；代价是临界区最长约数百µs级的中断屏蔽
// （≤USART_MAX_SEND_LEN一次memcpy）。仍保持"忙则丢弃"语义。
//================================================================
uint8_t Uart_try_send(UartType uartType, const uint8_t *buf, uint16_t bufLen)
{
    DMA_HandleTypeDef *hdma;
    uint32_t primask;
    uint8_t started = 0u;

    if (buf == NULL || bufLen == 0u || (unsigned)uartType >= Uart_Number) return 0u;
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

#ifdef __HAL_DMA_GET_TC_FLAG_INDEX
        __HAL_DMA_CLEAR_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
#else
        __HAL_DMA_CLEAR_FLAG(hdma, DMA_FLAG_TCIF0_4);
#endif
        hdma->State = HAL_DMA_STATE_READY;
        started = HAL_DMA_Start(hdma, (uint32_t)m_txData[uartType],
                                (uint32_t)&m_uart[uartType]->TDR, bufLen) == HAL_OK;
        /* HAL_DMA_Start内加了锁但未解锁，手动解锁以便下次调用 */
        __HAL_UNLOCK(hdma);
        if (!started) CLEAR_BIT(m_huart[uartType]->Instance->CR3, USART_CR3_DMAT);
    }
    __set_PRIMASK(primask);
    return started;
}

void Uart_send(UartType uartType, uint8_t *buf, uint16_t bufLen)
{
    (void)Uart_try_send(uartType, buf, bufLen);
}

//================================================================
// Uart_rxData_get：读取接收块的一部分，未读尾部留待下次调用
// 返回实际读取字节数，0表示无数据或参数无效
//================================================================
uint16_t Uart_rxData_get(UartType uartType, uint8_t *buf, uint16_t maxBufLen)
{
    if ((unsigned)uartType >= Uart_Number) return 0;
    return ReadQueue2(&m_rxFrameQue[uartType], buf, maxBufLen, QUEUE2_BUF_NUM);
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
        m_rxReadPos[u] = 0;

        /* CubeMX未使能UART全局中断，这里补齐IDLE中断与NVIC */
        __HAL_UART_ENABLE_IT(m_huart[u], UART_IT_IDLE);
        HAL_NVIC_SetPriority(m_irqn[u], UART_IRQ_PRIO, 0);
        HAL_NVIC_EnableIRQ(m_irqn[u]);

        /* CubeMX已配置DMA_CIRCULAR；保持接收，避免IDLE重启的接收空窗。 */
        HAL_UART_Receive_DMA(m_huart[u], m_rxBufQue[u].cBuff, QUEUE1_BUF_NUM);
    }
}

//================================================================
// 内部：收走循环DMA中的新增字节，HT/TC/IDLE共用同一个读游标
//================================================================
static void Uart_rxDrain(UartType u)
{
    FIFO_SUT_TYPE frame;
    uint16_t pos, old, tail;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();

    /* Read the live position, not a fixed HT/TC boundary: an IDLE IRQ may
       already have consumed that boundary before the DMA callback runs.
       DMA IRQs can preempt UART IRQs, so snapshot/copy/publication is atomic. */
    pos = (uint16_t)(QUEUE1_BUF_NUM - __HAL_DMA_GET_COUNTER(m_rxDma[u]));
    old = m_rxReadPos[u];
    if (pos != old)
    {
        if (pos > old)
        {
            frame.bufLen = pos - old;
            memcpy(frame.buf, m_rxBufQue[u].cBuff + old, frame.bufLen);
        }
        else
        {
            tail = QUEUE1_BUF_NUM - old;
            frame.bufLen = tail + pos;
            memcpy(frame.buf, m_rxBufQue[u].cBuff + old, tail);
            memcpy(frame.buf + tail, m_rxBufQue[u].cBuff, pos);
        }
        InQueue2(&m_rxFrameQue[u], &frame, QUEUE2_BUF_NUM);
        /* Even a full queue must advance: a later drain must not replay stale
           DMA bytes after the consumer frees room. Overload drops this block. */
        m_rxReadPos[u] = pos;
    }
    __set_PRIMASK(mask);
}

void Uart_rxPoll(UartType uartType)
{
    if ((unsigned)uartType >= Uart_Number) return;
    Uart_rxDrain(uartType);
}

/* Existing HAL circular-DMA completion paths call these weak user callbacks.
   HT guarantees service before a full lap, even with no UART IDLE gaps. */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    UartType u;
    for (u = Uart1; u < Uart_Number; ++u)
        if (m_huart[u] == huart) { Uart_rxDrain(u); return; }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    HAL_UART_RxHalfCpltCallback(huart);
}

/* The HAL DMA error path can stop RX before notifying the application.
   Recover that stopped receiver without interrupting a healthy circular RX. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    UartType u;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (u = Uart1; u < Uart_Number; ++u)
    {
        if (m_huart[u] == huart)
        {
            if (huart->RxState == HAL_UART_STATE_READY &&
                !(((DMA_Stream_TypeDef *)m_rxDma[u]->Instance)->CR & DMA_SxCR_EN))
            {
                /* This HAL's UART_DMAError sets RxState READY but leaves
                   DMAR set. Clear it before rearming the stopped stream. */
                CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAR);
                m_rxReadPos[u] = 0;
                HAL_UART_Receive_DMA(huart, m_rxBufQue[u].cBuff, QUEUE1_BUF_NUM);
            }
            break;
        }
    }
    __set_PRIMASK(mask);
}

//================================================================
// 内部：一路串口的IDLE中断处理（增量入队、清错误标志）
//================================================================
static void Uart_rxIdle_handler(UartType u)
{
    UART_HandleTypeDef *huart = m_huart[u];
    uint32_t isr;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET)    /* 空闲中断 */
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        Uart_rxDrain(u);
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

void Uart_SetBaudRate(UartType uartType, uint32_t baudRate)
{
    if (uartType >= Uart_Number || baudRate == 0u) return;
    UART_HandleTypeDef *huart = m_huart[uartType];
    if (huart->Init.BaudRate == baudRate) return;
    huart->Init.BaudRate = baudRate;
    const uint32_t pclk = (huart->Instance == USART1 || huart->Instance == USART6)
        ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    CLEAR_BIT(huart->Instance->CR1, USART_CR1_UE);
    huart->Instance->BRR = UART_DIV_SAMPLING16(pclk, baudRate, UART_PRESCALER_DIV1);
    SET_BIT(huart->Instance->CR1, USART_CR1_UE);
}
