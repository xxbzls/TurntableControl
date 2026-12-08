#ifndef __BSP_UTIL_H__
#define __BSP_UTIL_H__

/*=============================================================================
 * BSP公共工具
 *
 * 主循环轮询架构的通用调度原语，各应用/功能模块直接include使用。
 *============================================================================*/
#include <stdint.h>

/**
 * @brief  非阻塞软定时器检查（使用 HAL_GetTick）
 * @param  timer    调用者持有的周期时间戳（static变量，首次须为0）
 * @param  delayTime 周期（ms）
 * @retval 1=距上次触发已满delayTime（调用者执行周期业务）；
 *         0=未到点（立即返回，不阻塞主循环）
 * @note   无符号减法，HAL_GetTick回绕时依然正确。主循环轮询架构下
 *         实现"每N毫秒执行一次"的标准原语，替代阻塞式HAL_Delay。
 */
int32_t BSP_TimerCheck(uint32_t *timer, uint32_t delayTime);

#endif
