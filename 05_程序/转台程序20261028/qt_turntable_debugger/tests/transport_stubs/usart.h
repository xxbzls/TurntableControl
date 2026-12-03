#ifndef TT_TRANSPORT_TEST_USART_H
#define TT_TRANSPORT_TEST_USART_H
#include "main.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct { uint32_t CR, NDTR; } DMA_Stream_TypeDef;
typedef struct { void *Instance; uint32_t State; uint8_t *rxData; } DMA_HandleTypeDef;
typedef struct { uint32_t CR1, CR3, ISR, ICR, TDR; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; DMA_HandleTypeDef *hdmarx; uint32_t RxState, ErrorCode; } UART_HandleTypeDef;
typedef enum { USART1_IRQn, USART2_IRQn, USART3_IRQn, UART4_IRQn, UART5_IRQn, USART6_IRQn, UART7_IRQn } IRQn_Type;
extern USART_TypeDef tt_test_uart_registers[7];
#define USART1 (&tt_test_uart_registers[0])
#define USART2 (&tt_test_uart_registers[1])
#define USART3 (&tt_test_uart_registers[2])
#define UART4 (&tt_test_uart_registers[3])
#define UART5 (&tt_test_uart_registers[4])
#define USART6 (&tt_test_uart_registers[5])
#define UART7 (&tt_test_uart_registers[6])
extern UART_HandleTypeDef huart1, huart2, huart3, huart4, huart5, huart6, huart7;
extern DMA_HandleTypeDef hdma_usart1_rx, hdma_usart2_rx, hdma_usart3_rx, hdma_uart4_rx, hdma_uart5_rx, hdma_usart6_rx, hdma_uart7_rx;
extern DMA_HandleTypeDef hdma_usart1_tx, hdma_usart2_tx, hdma_usart3_tx, hdma_uart4_tx, hdma_uart5_tx, hdma_usart6_tx, hdma_uart7_tx;
#define DMA_SxCR_EN 1u
#define USART_CR3_DMAT 1u
#define USART_CR3_DMAR 2u
#define UART_IT_IDLE 4u
#define UART_FLAG_IDLE 4u
#define USART_ISR_ORE 8u
#define USART_ISR_NE 16u
#define USART_ISR_FE 32u
#define USART_ISR_PE 64u
#define USART_ICR_ORECF USART_ISR_ORE
#define USART_ICR_NECF USART_ISR_NE
#define USART_ICR_FECF USART_ISR_FE
#define USART_ICR_PECF USART_ISR_PE
#define RESET 0u
#define DMA_FLAG_TCIF0_4 1u
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_DMA_STATE_READY 0u
#define HAL_UART_STATE_BUSY_RX 1u
#define HAL_UART_STATE_READY 0u
#define SET_BIT(r,b) ((r) |= (b))
#define CLEAR_BIT(r,b) ((r) &= ~(b))
#define __HAL_DMA_CLEAR_FLAG(h,f) ((void)(h),(void)(f))
#define __HAL_UNLOCK(h) ((void)(h))
uint32_t tt_test_dma_counter(DMA_HandleTypeDef *dma);
#define __HAL_DMA_GET_COUNTER(h) tt_test_dma_counter(h)
#define __HAL_UART_ENABLE_IT(h,i) SET_BIT((h)->Instance->CR1,(i))
#define __HAL_UART_GET_FLAG(h,f) ((h)->Instance->ISR & (f))
#define __HAL_UART_CLEAR_IDLEFLAG(h) ((h)->Instance->ISR &= ~UART_FLAG_IDLE)
int HAL_DMA_Start(DMA_HandleTypeDef *dma, uint32_t source, uint32_t destination, uint32_t length);
int HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t size);
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t priority, uint32_t subpriority);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);
void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
#ifdef __cplusplus
}
#endif
#endif
