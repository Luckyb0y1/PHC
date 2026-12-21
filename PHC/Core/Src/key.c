#include "key.h"

#define KEY_DEBOUNCE_MS 20U

static GPIO_PinState stable_level, last_level;
static uint32_t change_ms;

void Key_Init(void)
{
  /* 上电时若按键已经按住，不直接启动电机；先松开再按才会触发。 */
  stable_level = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);
  last_level = stable_level;
  change_ms = HAL_GetTick();
}

uint8_t Key_Pressed(void)
{
  GPIO_PinState level = HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin);
  uint32_t now = HAL_GetTick();

  if (level != last_level)
  {
    last_level = level;
    change_ms = now; /* 电平刚变化，重新开始计时，忽略接点抖动。 */
  }
  if ((level == stable_level) || ((uint32_t)(now - change_ms) < KEY_DEBOUNCE_MS))
    return 0U;

  stable_level = level;
  return level == GPIO_PIN_RESET; /* 只在稳定下降沿触发，不在按住期间重复触发。 */
}
