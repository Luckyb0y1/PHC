#include "display.h"
#include "main.h"
#include "OLED.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 主循环解析车端的 S 短报文，同时兼容原 16 列调试数据。 */
static char csv[160];
static uint16_t length;
static uint8_t valid;
static uint32_t received_ms;
static long motor, fault, angle, average;

void Display_Reset(void)
{
  length = valid = 0U;  /* 切换连接时丢弃上一辆车的半行数据 */
}

static void ParseLine(void)
{
  long value[16];
  char *p = csv, *end;
  uint8_t i, count = 16U;
  if (p[0] == 'S' && p[1] == ',') { p += 2; count = 4U; }
  for (i = 0; i < count; i++)
  {
    value[i] = strtol(p, &end, 10);
    if (end == p || *end != (i + 1U == count ? '\0' : ',')) return;
    p = end + 1;
  }
  if (value[0] < 0 || value[0] > 1 || value[1] < 0 || value[1] > 4 ||
      value[2] < -36000 || value[2] > 36000) return;
  if (count == 16U)
  {
    /* 旧格式的第 3 列是角度偏差，加第 15 列的目标角才是实际倾角。 */
    if (value[14] < -18000 || value[14] > 18000) return;
    value[2] += value[14];
    value[3] = value[13];
  }
  if (value[3] < -99999 || value[3] > 99999) return;
  motor = value[0];
  fault = value[1];
  angle = value[2];
  average = value[3];
  received_ms = HAL_GetTick();
  valid = 1U;
}

/* 一条 CSV 可以跨多个 +IPD，一包也可能包含多行；仅以换行作为记录边界。 */
void Display_Receive(uint8_t byte)
{
  if (byte == '\n')
  {
    if (length && length < sizeof(csv))
    {
      csv[length] = '\0';
      ParseLine();
    }
    length = 0;
  }
  else if (byte != '\r' && length < sizeof(csv)) csv[length++] = (char)byte;
}

/* 4 行各 16 格。前三行来自车端，最后一行始终显示本地按键。 */
static char text[4][17];
static void FormatScreen(uint8_t keys, uint32_t now)
{
  static const char *const faults[] = {"", "E1 IMU", "E2 I2C", "E3 TIME", "E4 FALL"};
  static const char *const drive[] = {"", "FWD", "BACK", ""};
  static const char *const turn[] = {"", "LEFT", "RIGHT", ""};
  const char *d = drive[keys & 3U], *t = turn[(keys >> 2) & 3U];
  if (valid && now - received_ms < 1500U)
  {
    long magnitude = labs(angle);
    snprintf(text[0], 17, "PHC   %s", fault ? faults[fault] : (motor ? "RUN" : "IDLE"));
    snprintf(text[1], 17, "ANG %c%ld.%02ld deg", angle < 0 ? '-' : '+', magnitude / 100, magnitude % 100);
    snprintf(text[2], 17, "SPD %+ld cps", average);
  }
  else
  {
    strcpy(text[0], "PHC   NO DATA");
    strcpy(text[1], "ANG --.-- deg");
    strcpy(text[2], "SPD ---- cps");
  }
  snprintf(text[3], 17, "KEY %s%s%s", *d || *t ? d : "-", *d && *t ? "+" : "", t);
}

void Display_Process(uint8_t keys)
{
  static char shown[64];
  static uint8_t index = 64U, first = 1U;
  static uint32_t refresh_ms;
  uint32_t now = HAL_GetTick();
  if (index == 64U)
  {
    if (!first && now - refresh_ms < 100U) return;
    first = 0U;
    refresh_ms = now;
    FormatScreen(keys, now);
    index = 0;
  }
  /* 每轮最多改写一个字符，随即回到 ESP8266_Process，避免整屏写入拖慢心跳。 */
  while (index < 64U)
  {
    uint8_t pos = index++, row = pos / 16U, col = pos % 16U;
    char c = col < strlen(text[row]) ? text[row][col] : ' ';
    if (shown[pos] == c) continue;
    OLED_ShowChar(row + 1U, col + 1U, c);
    shown[pos] = c;
    break;
  }
}
