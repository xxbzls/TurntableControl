#ifndef __FUNCTION_H__
#define __FUNCTION_H__

/*=============================================================================
 * 业务功能模块（Function）
 *
 * 集中存放应用层业务功能函数，由app_task调度：
 *   - Function_Init  ：功能模块初始化（App_Task_Init末尾调用一次）；
 *   - Function_1msIsr：1ms中断业务入口（TIM1回调内调用，当前负责中断内
 *     FPGA寄存器读写与数据获取——运行期全部FMC访问集中于此路径）；
 *   - Function_Task  ：功能模块周期调度（App_Task主循环反复调用，
 *     各功能内部自带周期控制，互不阻塞，仅读缓存/提交写请求）。
 *
 * 当前包含的功能：
 *   1）中断内FPGA数据获取（Function_1msIsr，编码器快照/DIN/健康监视/
 *      写请求执行）；
 *   2）速度闭环（vel_ctrl模块，MODE VEL：DAC2+编码器CH2，纯PID，见vel_ctrl.h）；
 *   3）位置闭环（pos_ctrl模块，MODE POS：梯形/三角形规划+位置跟踪+速度PID，可选终段微步，见pos_ctrl.h）；
 *   4）1kHz STREAM遥测流（$set,STREAM,1开关；9通道JustFloat兼容帧：
 *      三路编码器角度/帧计数/DIN/速度目标·实际·输出/位置目标）；
 *   5）CONSOLE命令集（MODE/VSEL/PSEL/PVMAX/PACC/PDEC/PJERK/PMOTION/ENABLE/PIDV/PIDP/STOP/ESTOP/
 *      STREAM/STATUS/POSSTAT/POSCLR/STATS/FAULT）；
 *   6）3路编码器数据每1秒经RS422_1（USART1，DMA）上报（流开启时抑制）。
 *
 * 上下文约束：Function_1msIsr内禁止阻塞/printf/命令解析，只做FMC访问
 * 和缓存更新（运行期全部FMC访问集中于此，主循环零FMC访问）；新增ISR级
 * 业务在此函数内按序扩展。
 *============================================================================*/

/* 功能模块初始化（基础外设就绪后调用）。 */
void Function_Init(void);
/* 1ms中断业务入口：仅TIM1 1ms中断内调用，禁止主循环/其他中断调用。 */
void Function_1msIsr(void);
/* 功能模块周期调度：由主循环App_Task()反复调用。 */
void Function_Task(void);

#endif
