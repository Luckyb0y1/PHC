#include "remote.h"
#include "usart.h"

#define REMOTE_TIMEOUT_MS 300U

static volatile uint32_t last_ms;
static volatile uint8_t keys, released, remote_seen;

void Remote_Init(void)
{
  /* 进入透传后接管 RX。第一帧有效按键或心跳到达后，改发 OLED 短报文。 */
  remote_seen = 0U;
  __HAL_UART_CLEAR_OREFLAG(&huart2);
  HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
}

/* 识别过遥控器就保持短报文，避免短暂丢包时突然增加发送量。 */
uint8_t Remote_Seen(void)
{
  return remote_seen;
}

/* 启停或倾倒后，必须先收到四键全松开的新帧，再接受方向键。 */
void Remote_Reset(void)
{
  released = 0U;
}

/* 一次只取一字节。固定帧 A5、按键低四位、按键逐位取反、5A，允许拆包和粘包。 */
void USART2_IRQHandler(void)
{
  static uint8_t step, mask;
  uint32_t sr = USART2->SR;
  uint8_t b = (uint8_t)USART2->DR;  /* F1 顺序读 SR、DR 清除接收和溢出标志 */
  if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) { step = 0U; return; }
  if (b == 0xA5U) { step = 1U; return; }
  if (step == 1U && b < 16U) { mask = b; step = 2U; return; }
  if (step == 2U && (b ^ mask) == 0xFFU) { step = 3U; return; }
  if (step == 3U && b == 0x5AU)
  {
    uint32_t now = HAL_GetTick();
    if (now - last_ms >= REMOTE_TIMEOUT_MS) released = 0U;
    if (mask == 0U) released = 1U;
    keys = mask;
    last_ms = now;
    remote_seen = 1U;
  }
  step = 0U;
}

void Remote_GetTargets(float *speed_cps, float *diff_cps)
{
  uint8_t k;
  /* 每 10 ms 拍取一次完整状态。超时只撤销遥控，车仍由原三环保持直立。 */
  __disable_irq();
  if (HAL_GetTick() - last_ms >= REMOTE_TIMEOUT_MS) released = 0U;
  k = released ? keys : 0U;
  __enable_irq();
  /* 位 0~3 分别是前、后、左、右。同轴两个键相抵，跨轴可组合。 */
  if ((k & 3U) == 1U)      *speed_cps = REMOTE_FORWARD_CPS;
  else if ((k & 3U) == 2U) *speed_cps = REMOTE_BACKWARD_CPS;
  else                     *speed_cps = 0.0f;  /* 前后全松或同时按下 */
  *diff_cps = REMOTE_LEFT_CPS * ((int)((k >> 2) & 1U) - (int)((k >> 3) & 1U));
}
