#include "ESP8266.h"
#include "usart.h"
#include <string.h>

#define ESP_WIFI_SSID "PHC"
#define ESP_WIFI_PASSWORD "12345678"
#define ESP_SERVER_IP "192.168.4.1"
#define ESP_SERVER_PORT "3333"

static uint8_t esp_ready;

/* 丢弃串口中残留的上一次应答，避免下一条 AT 命令误读旧的 OK。 */
static void ESP8266_Drain(void)
{
  uint8_t byte;
  uint32_t start = HAL_GetTick();
  while (((uint32_t)(HAL_GetTick() - start) < 200U) &&
         (HAL_UART_Receive(&huart2, &byte, 1U, 2U) == HAL_OK)) {}
}

static HAL_StatusTypeDef ESP8266_Wait(const char *expected, uint32_t timeout_ms)
{
  /* 逐字节收集模块回复：遇到预期文本成功，遇到 ERROR/FAIL 立即失败。 */
  char response[160];
  uint16_t count = 0U;
  uint8_t byte;
  uint32_t start = HAL_GetTick();
  response[0] = '\0';
  while ((uint32_t)(HAL_GetTick() - start) < timeout_ms)
  {
    if (HAL_UART_Receive(&huart2, &byte, 1U, 10U) != HAL_OK) continue;
    if (count >= sizeof(response) - 1U)
    {
      memmove(response, response + 80, sizeof(response) - 81U);
      count = sizeof(response) - 81U;
    }
    response[count++] = (char)byte;
    response[count] = '\0';
    if (strstr(response, expected) != 0) return HAL_OK;
    if ((strstr(response, "ERROR\r\n") != 0) ||
        (strstr(response, "FAIL\r\n") != 0)) return HAL_ERROR;
  }
  return HAL_TIMEOUT;
}

static HAL_StatusTypeDef ESP8266_Command(const char *command, const char *reply,
                                         uint32_t timeout_ms)
{
  /* Init 按顺序调用这里配置 Wi-Fi/TCP；只有进入透传后 printf 才能发数据。 */
  ESP8266_Drain();
  if (HAL_UART_Transmit(&huart2, (uint8_t *)command,
                        (uint16_t)strlen(command), 200U) != HAL_OK) return HAL_ERROR;
  return ESP8266_Wait(reply, timeout_ms);
}

HAL_StatusTypeDef ESP8266_Init(void)
{
  /* main.c 在启动 TIM4 前运行这段配置，因此 AT 指令等待不会占用控制节拍。 */
  uint8_t attempt;
  esp_ready = 0U;
  HAL_Delay(700U); /* 等待模块上电完成，EN/RST 由硬件保持高电平。 */
  for (attempt = 0U; attempt < 3U; attempt++)
    if (ESP8266_Command("AT\r\n", "OK\r\n", 500U) == HAL_OK) break;
  if (attempt == 3U)
  {
    /* STM32 单独复位时 ESP 可能仍在透传：+++ 前后都要留 1 秒静默。 */
    HAL_Delay(1100U);
    if (HAL_UART_Transmit(&huart2, (uint8_t *)"+++", 3U, 200U) != HAL_OK)
      return HAL_ERROR;
    HAL_Delay(1100U);
    if (ESP8266_Command("AT\r\n", "OK\r\n", 1000U) != HAL_OK)
      return HAL_ERROR;
  }
  if (ESP8266_Command("ATE0\r\n", "OK\r\n", 500U) != HAL_OK) return HAL_ERROR;
  /* 清理上次透传留下的 TCP 连接；无连接时返回 ERROR 可以忽略。 */
  (void)ESP8266_Command("AT+CIPCLOSE\r\n", "OK\r\n", 1000U);
  if (ESP8266_Command("AT+CIPMODE=0\r\n", "OK\r\n", 1000U) != HAL_OK)
    return HAL_ERROR;
  if (ESP8266_Command("AT+CWMODE_CUR=1\r\n", "OK\r\n", 1000U) != HAL_OK)
    return HAL_ERROR;
  if (ESP8266_Command("AT+CWJAP_CUR=\"" ESP_WIFI_SSID "\",\""
                      ESP_WIFI_PASSWORD "\"\r\n", "OK\r\n", 15000U) != HAL_OK)
    return HAL_ERROR;
  if (ESP8266_Command("AT+CIPMUX=0\r\n", "OK\r\n", 1000U) != HAL_OK)
    return HAL_ERROR;
  if (ESP8266_Command("AT+CIPMODE=1\r\n", "OK\r\n", 1000U) != HAL_OK)
    return HAL_ERROR;
  /* AP 默认 IP 通常为 192.168.4.1；遥控器与电脑主机使用相同配置。 */
  if (ESP8266_Command("AT+CIPSTART=\"TCP\",\"" ESP_SERVER_IP
                      "\"," ESP_SERVER_PORT "\r\n", "CONNECT\r\n", 6000U) != HAL_OK)
    return HAL_ERROR;
  if (ESP8266_Command("AT+CIPSEND\r\n", ">", 2000U) != HAL_OK)
    return HAL_ERROR;
  esp_ready = 1U;
  return HAL_OK;
}

uint8_t ESP8266_IsReady(void)
{
  return esp_ready;
}

HAL_StatusTypeDef ESP8266_Send(const uint8_t *data, uint16_t length)
{
  if ((!esp_ready) || (data == 0) || (length == 0U)) return HAL_ERROR;
  /* printf.c 按字节调用：透传中的 ESP8266 会把这些串口字节发往主机。
   * 串口失败快速返回；控制模块不调用此函数，调试可以随时关闭。
   */
  return HAL_UART_Transmit(&huart2, (uint8_t *)data, length, 2U);
}
