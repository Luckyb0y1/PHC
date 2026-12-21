#include "encoder.h"

HAL_StatusTypeDef Encoder_Start(Encoder_t *encoder, TIM_HandleTypeDef *timer,
                                int8_t direction)
{
  if ((encoder == 0) || (timer == 0) ||
      ((direction != 1) && (direction != -1)))
  {
    return HAL_ERROR;
  }

  /* 两相编码器靠 CH1/CH2 的相位关系判断正反转；Control_Init 调用这里。 */
  if (HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return HAL_ERROR;
  }

  encoder->timer = timer;
  encoder->direction = direction;
  /* 记录当前计数，避免第一次采样把上电前的计数误当成速度。 */
  encoder->previous = (uint16_t)__HAL_TIM_GET_COUNTER(timer);
  encoder->position = 0;
  encoder->delta = 0;
  encoder->speed_cps = 0.0f;
  return HAL_OK;
}

void Encoder_Update(Encoder_t *encoder, uint32_t elapsed_ms)
{
  uint16_t current;
  uint16_t wrapped_delta;
  int32_t signed_delta;

  if ((encoder == 0) || (encoder->timer == 0) || (elapsed_ms == 0U))
  {
    return;
  }

  current = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->timer);
  /* 定时器只保存 16 位计数；无符号减法可处理 65535 回绕到 0。 */
  wrapped_delta = (uint16_t)(current - encoder->previous);
  encoder->previous = current;
  /* 将差值映射到 [-32768, 32767]；要求每次采样变化小于 32768 计数。 */
  signed_delta = (wrapped_delta < 0x8000U) ? (int32_t)wrapped_delta
                                          : ((int32_t)wrapped_delta - 65536);
  /* direction 把两轮前进方向统一为正；乘 1000/dt 换算成 cps。
   * control.c 使用这里的 delta 累加 5 拍，降低低速时单拍计数量化的影响。
   */
  encoder->delta = signed_delta * (int32_t)encoder->direction;
  encoder->position += encoder->delta;
  encoder->speed_cps = ((float)encoder->delta * 1000.0f) / (float)elapsed_ms;
}

void Encoder_Zero(Encoder_t *encoder)
{
  if ((encoder == 0) || (encoder->timer == 0))
  {
    return;
  }

  /* 清零软件位置时同步更新采样基准，下一次增量仍从当前时刻算起。 */
  encoder->previous = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->timer);
  encoder->position = 0;
  encoder->delta = 0;
  encoder->speed_cps = 0.0f;
}
