#ifndef MOTION_TEST_GPIO_H
#define MOTION_TEST_GPIO_H
#include <stdint.h>
typedef enum { GPIO_PIN_RESET=0, GPIO_PIN_SET=1 } GPIO_PinState;
#define F_INNER_ENABLE_OUT_GPIO_Port ((void *)0xcu)
#define F_INNER_ENABLE_OUT_Pin ((uint16_t)(1u << 12))
#define F_OUTER_ENABLE_OUT_GPIO_Port ((void *)0xcu)
#define F_OUTER_ENABLE_OUT_Pin ((uint16_t)(1u << 10))
#ifdef __cplusplus
extern "C" {
#endif
void HAL_GPIO_WritePin(void *port,uint16_t pin,GPIO_PinState state);
#ifdef __cplusplus
}
#endif
#endif
