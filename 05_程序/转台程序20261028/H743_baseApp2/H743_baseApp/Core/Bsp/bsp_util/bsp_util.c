/*=============================================================================
 * BSP公共工具
 *
 * 提供主循环轮询架构的通用调度原语实现，接口见bsp_util.h。
 *============================================================================*/
#include "bsp_util.h"
#include "stm32h7xx.h"

int32_t BSP_TimerCheck(uint32_t *timer, uint32_t delayTime)
{
    if ((HAL_GetTick() - *timer) >= delayTime)
    {
        *timer = HAL_GetTick();
        return 1;
    }
    return 0;
}
