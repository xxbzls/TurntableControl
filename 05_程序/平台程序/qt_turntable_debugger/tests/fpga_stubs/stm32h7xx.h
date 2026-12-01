#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t milliseconds);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t value);
void __DMB(void);
void __DSB(void);
#ifdef __cplusplus
}
#endif
