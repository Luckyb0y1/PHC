#ifndef BALANCE_TIMER_H
#define BALANCE_TIMER_H

#include "main.h"

/* TIM4 在 tim.c/PHC.ioc 中配置为 100 Hz，不占外部引脚。
 * main.c 初始化外设后调用 Start，之后在 while 中调用 TakeTick。
 * 节拍只决定何时执行 Control_Process；IMU、编码器和 PWM 操作均在主循环中完成。
 */
HAL_StatusTypeDef BalanceTimer_Start(void);
/* 返回 1 表示有待处理的 10 ms 节拍，同时清除标志；返回 0 则继续轮询。 */
uint8_t BalanceTimer_TakeTick(void);

#endif
