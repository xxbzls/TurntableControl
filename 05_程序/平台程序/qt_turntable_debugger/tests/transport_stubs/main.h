#ifndef TT_TRANSPORT_TEST_MAIN_H
#define TT_TRANSPORT_TEST_MAIN_H
#ifndef TT_HOST_TEST
#error Transport HAL stubs are for host tests only
#endif
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint32_t tt_test_get_primask(void);
void tt_test_disable_irq(void);
void tt_test_set_primask(uint32_t value);
#define __get_PRIMASK tt_test_get_primask
#define __disable_irq tt_test_disable_irq
#define __set_PRIMASK tt_test_set_primask
#ifdef __cplusplus
}
#endif
#endif
