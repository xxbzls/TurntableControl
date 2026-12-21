#pragma once
#include <stdint.h>
#include "fpga_io.h"
#include "vel_ctrl.h"
#include "pos_ctrl.h"
#define USART_MAX_SEND_LEN 300
#define UART_RS422_1 0
#define UART_RS422_2 5
#define UART_RS422_3 3
#define UART_DEBUG_PORT UART_RS422_2
#define UART_NET_STATUS_PORT UART_RS422_1
#define UART_INS_STATUS_PORT UART_RS422_3
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t mask){(void)mask;}
static inline void __DMB(void){}
uint16_t Uart_rxData_get(int uart,uint8_t *bytes,uint16_t size);
int Uart_tx_busy(int uart);
void Uart_send(int uart,uint8_t *bytes,uint16_t size);
uint8_t Uart_try_send(int uart,const uint8_t *bytes,uint16_t size);
uint32_t App_Timer1_GetTick(void);
void App_Watchdog_ReportMainProgress(void);
