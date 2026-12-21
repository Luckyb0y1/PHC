#include "I2C.h"

I2C_HandleTypeDef hi2c2;

void MX_I2C2_Init(void)
{
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK) Error_Handler();
}

void HAL_I2C_MspInit(I2C_HandleTypeDef *handle)
{
  GPIO_InitTypeDef gpio = {0};
  if (handle->Instance != I2C2) return;

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C2_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  gpio.Mode = GPIO_MODE_AF_OD;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
  /* F1 的复用开漏模式不启用内部上拉；确认板上已有上拉即可。 */
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *handle)
{
  if (handle->Instance != I2C2) return;
  __HAL_RCC_I2C2_CLK_DISABLE();
  HAL_GPIO_DeInit(GPIOB, GPIO_PIN_10 | GPIO_PIN_11);
}

HAL_StatusTypeDef I2C_Read(uint8_t address7, uint8_t reg, uint8_t *data, uint16_t size)
{
  if ((data == 0) || (size == 0U)) return HAL_ERROR;
  return HAL_I2C_Mem_Read(&hi2c2, (uint16_t)address7 << 1,
                          reg, I2C_MEMADD_SIZE_8BIT, data, size, 10U);
}

HAL_StatusTypeDef I2C_WriteByte(uint8_t address7, uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c2, (uint16_t)address7 << 1,
                           reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, 100U);
}

HAL_StatusTypeDef I2C_Probe(uint8_t address7)
{
  return HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)address7 << 1, 1U, 20U);
}

HAL_StatusTypeDef I2C_Recover(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t i;
  HAL_I2C_DeInit(&hi2c2);
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /* 开漏输出置 1 只是释放总线，高电平仍由总线上拉提供。 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
  gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_Delay(1U);
  if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET)
  {
    for (i = 0U; (i < 9U) &&
         (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET); i++)
    {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
      HAL_Delay(1U);
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
      HAL_Delay(1U);
    }
    /* 产生 STOP：SCL 为高时释放 SDA。 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_RESET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_Delay(1U);
  }
  if ((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_RESET) ||
      (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_RESET))
  {
    MX_I2C2_Init();
    return HAL_ERROR;
  }
  MX_I2C2_Init();
  return HAL_OK;
}
