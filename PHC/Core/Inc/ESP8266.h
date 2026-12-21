#ifndef PHC_ESP8266_H
#define PHC_ESP8266_H

#include "main.h"

/* USART2 PA2/PA3 接车载 ESP-01S，115200 8N1。
 * main.c 上电时调用 Init 加入主机 PHC 热点、连接 192.168.4.1:3333，
 * 然后进入透传；printf.c 的 fputc 再调用 Send 发出调试字符。
 * 透传下行由 remote.c 的 USART2 中断接收，只提供速度和差速目标。
 */
HAL_StatusTypeDef ESP8266_Init(void);
uint8_t ESP8266_IsReady(void);
/* 仅在透传连接成功后发送调试字节，不操作电机或 IMU。 */
HAL_StatusTypeDef ESP8266_Send(const uint8_t *data, uint16_t length);

#endif
