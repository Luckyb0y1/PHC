#include "key.h"

/* PA4 前、PB1 后、PA6 左、PA7 右。四个常开按键的另一端都接 GND。 */
void Key_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_4 | GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_INPUT;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_1;
  HAL_GPIO_Init(GPIOB, &gpio);
}

/* 每个按键独立消抖，连续稳定 20 ms 才更新。按住保留对应位，支持组合。 */
uint8_t Key_Read(void)
{
  static uint32_t changed[4];
  static uint8_t previous, stable;
  uint8_t i, raw = 0U;
  uint32_t pa = GPIOA->IDR;
  uint32_t now = HAL_GetTick();
  /* 按下为低电平。PB1 仍对应按键帧的第 1 位，OLED 和车端都按后退处理。 */
  if (!(pa & GPIO_PIN_4))         raw |= 0x01U; /* 前 */
  if (!(GPIOB->IDR & GPIO_PIN_1)) raw |= 0x02U; /* 后 */
  if (!(pa & GPIO_PIN_6))         raw |= 0x04U; /* 左 */
  if (!(pa & GPIO_PIN_7))         raw |= 0x08U; /* 右 */
  for (i = 0U; i < 4U; i++)
  {
    uint8_t bit = (uint8_t)(1U << i);
    if ((raw ^ previous) & bit) changed[i] = now;
    if (now - changed[i] >= 20U) stable = (stable & ~bit) | (raw & bit);
  }
  previous = raw;
  return stable;
}
