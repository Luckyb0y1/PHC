#include "ESP8266.h"
#include "display.h"
#include "usart.h"
#include <string.h>
#include <stdlib.h>

/* 与车端的 STA 透传配对。_CUR 参数掉电失效，遥控器每次上电自动配置。 */
static const char *const setup[] = {
  "AT\r\n", "ATE0\r\n", "AT+CWMODE_CUR=2\r\n",
  "AT+CWSAP_CUR=\"PHC\",\"12345678\",1,3\r\n",
  "AT+CIPMUX=1\r\n", "AT+CIPSERVER=1,3333\r\n"
};
#define SETUP_COUNT (sizeof(setup) / sizeof(setup[0]))
#define SEND_PERIOD_MS 80U
#define RX_SIZE 512U

/* 发送 AT 的同时车端还在上传 CSV，中断只收字节，主循环解析 AT 应答。 */
static uint8_t byte_in, rx[RX_SIZE];
static volatile uint16_t head, tail;
static volatile uint8_t rx_error;
static enum { BOOT, CONFIG, IDLE, PROMPT, RESULT } state;
static uint8_t command, sent_keys, mux_active;
static int8_t link_id = -1;
static uint32_t started, last_send;
static char line[96];
static uint16_t used, remaining;
static uint8_t from_car;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  uint16_t next = (head + 1U) % RX_SIZE;
  if (next == tail) rx_error = 1U;
  else { rx[head] = byte_in; head = next; }
  HAL_UART_Receive_IT(uart, &byte_in, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  rx_error = 1U;
  HAL_UART_Receive_IT(uart, &byte_in, 1U);
}

void ESP8266_Init(void)
{
  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_UART_Receive_IT(&huart2, &byte_in, 1U);
  started = HAL_GetTick();
}

static void Send(const char *text)
{
  started = HAL_GetTick();
  if (HAL_UART_Transmit(&huart2, (const uint8_t *)text, (uint16_t)strlen(text), 20U) != HAL_OK)
    rx_error = 1U;
}

static void Restart(void)
{
  state = BOOT;
  link_id = -1;
  Display_Reset();
  used = remaining = 0U;
  started = HAL_GetTick();
}

static void Reply(void)
{
  if (!strcmp(line, "ready")) { Restart(); return; }
  if (line[0] >= '0' && line[0] <= '4' && !strcmp(line + 1, ",CLOSED"))
  {
    if (link_id == line[0] - '0') { link_id = -1; Display_Reset(); }
    return;
  }
  /* 主机单独复位时，多连接模式可能已开启。已有连接的固件会拒绝重复设置。 */
  if (state == CONFIG && command == 4U && !strcmp(line, "link is builded"))
  {
    mux_active = 1U;  /* 等紧随其后的 ERROR 后再发建服指令 */
    return;
  }
  if (state == CONFIG && (!strcmp(line, "OK") ||
      (command == 4U && mux_active && !strcmp(line, "ERROR"))))
  {
    if (++command == SETUP_COUNT) state = IDLE;
    else Send(setup[command]);
  }
  else if (state == RESULT && !strcmp(line, "SEND OK")) state = IDLE;
  else if (!strcmp(line, "ERROR") || !strcmp(line, "SEND FAIL") || !strcmp(line, "FAIL"))
  {
    if (state == PROMPT || state == RESULT) { link_id = -1; Display_Reset(); state = IDLE; }
    else Restart();
  }
}

/* 按 +IPD 声明的字节数把车端日志交给 display.c，避免把日志中的字符误当成 AT 应答。
 * 由车端实际上传的连接号选择发送对象，车端重连后编号可以变化。 */
static void Receive(uint8_t b, uint8_t keys)
{
  if (remaining)
  {
    if (from_car) Display_Receive(b);
    remaining--;
    return;
  }
  if (state == PROMPT && b == '>')
  {
    uint8_t frame[4] = {0xA5U, keys, (uint8_t)~keys, 0x5AU};
    used = 0U;
    state = RESULT;
    sent_keys = keys;
    started = last_send = HAL_GetTick();
    if (HAL_UART_Transmit(&huart2, frame, sizeof(frame), 10U) != HAL_OK) rx_error = 1U;
    return;
  }
  if (b == '\r' || (b == ' ' && !used)) return;
  if (b == '\n')
  {
    line[used] = 0;
    if (used) Reply();
    used = 0U;
    return;
  }
  if (b == ':' && used >= 8U && !strncmp(line, "+IPD,", 5) &&
      line[5] >= '0' && line[5] <= '4' && line[6] == ',')
  {
    line[used] = 0;
    remaining = (uint16_t)atoi(line + 7);
    if (link_id < 0) link_id = (int8_t)(line[5] - '0');
    from_car = (link_id == line[5] - '0');
    used = 0U;
    return;
  }
  if (used < sizeof(line) - 1U) line[used++] = (char)b;
}

void ESP8266_Process(uint8_t keys)
{
  char send_cmd[] = "AT+CIPSEND=0,4\r\n";
  uint32_t now;
  if (rx_error) { rx_error = 0U; tail = head; Restart(); }
  while (tail != head)
  {
    uint8_t b = rx[tail];
    tail = (tail + 1U) % RX_SIZE;
    Receive(b, keys);
  }
  now = HAL_GetTick();
  if (state == BOOT && now - started >= 1000U)
  {
    command = mux_active = 0U;
    state = CONFIG;
    Send(setup[0]);
  }
  else if (state == IDLE && link_id >= 0 &&
           (keys != sent_keys || now - last_send >= SEND_PERIOD_MS))
  {
    /* 键值变化立即发送；没有变化也要发心跳，让车端能判定失联。 */
    send_cmd[11] = (char)('0' + link_id);
    state = PROMPT;
    Send(send_cmd);
  }
  else if (state == CONFIG && now - started >= 3000U) Restart();
  else if ((state == PROMPT || state == RESULT) && now - started >= 1000U) Restart();
}
