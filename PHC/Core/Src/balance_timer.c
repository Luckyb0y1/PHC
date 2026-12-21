#include "balance_timer.h"
#include "tim.h"

/* TIM4 中断写入、主循环读取；volatile 保证每次都读取最新标志。 */
static volatile uint8_t pending;

HAL_StatusTypeDef BalanceTimer_Start(void)
{
  /* main.c 完成 IMU 和电机初始化后启动 TIM4，此后每 10 ms 产生一次更新中断。 */
  pending = 0U;
  return HAL_TIM_Base_Start_IT(&htim4);
}

uint8_t BalanceTimer_TakeTick(void)
{
  uint8_t ready;
  /* 读取并清零时暂时屏蔽 TIM4 更新中断，防止新节拍恰好被清掉。 */
  __HAL_TIM_DISABLE_IT(&htim4, TIM_IT_UPDATE);
  ready = pending;
  pending = 0U;
  __HAL_TIM_ENABLE_IT(&htim4, TIM_IT_UPDATE);
  /* main.c 收到 1 后调用 Control_Process，实际间隔由 control.c 的 HAL_GetTick 计算。 */
  return ready;
}

/* stm32f1xx_it.c 的 TIM4_IRQHandler 调用 HAL_TIM_IRQHandler，HAL 再回调这里。
 * 中断仅置位：I2C 读 IMU、计算 PID、更新 PWM 和无线打印都不在中断中执行。
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
  if (timer->Instance == TIM4) pending = 1U;
}
