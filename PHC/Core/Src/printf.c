#include "printf.h"
#include "IMU.h"
#include "ESP8266.h"
#include "control.h"
#include "remote.h"
#include <stdio.h>

static uint32_t last_sample_count;
static uint32_t last_status_ms;
static uint8_t last_ready;
static uint32_t motor_print_ms;

/* Keil ARMCC 的 printf 串口重定向；不要在中断函数中调用 printf。 */
#if defined(__CC_ARM)
#pragma import(__use_no_semihosting)
struct __FILE { int handle; };
FILE __stdout;
void _sys_exit(int status) { (void)status; while (1) {} }
#endif

int fputc(int ch, FILE *stream)
{
  uint8_t byte = (uint8_t)ch;
  (void)stream;
  /* stdio 的 printf 最终逐字节调用这里，再由 ESP8266_Send 送到 USART2。
   * ESP 未连接时仅丢弃调试字符；control.c 不通过 printf 取传感器数据。
   */
  if (!ESP8266_IsReady()) return ch;
  return ESP8266_Send(&byte, 1U) == HAL_OK ? ch : EOF;
}

static void Printf_IMU_Status(void)
{
  printf("IMU %s, ADDR=0x%02X MPU=0x%02X MAG=0x%02X ID68=0x%02X ID69=0x%02X STEP=%u ST=%u ERR=0x%lX PRE=%u,%u REC=%u\r\n",
         IMU_ready ? "OK" : "FAIL", IMU_mpu_addr, IMU_mpu_id, IMU_mag_id,
         IMU_id68, IMU_id69, (unsigned int)IMU_fail_step,
         (unsigned int)IMU_i2c_status, (unsigned long)IMU_i2c_error,
         IMU_bus_before_scl, IMU_bus_before_sda, IMU_bus_recovered);
}

void Printf_Init(void)
{
  /* 只初始化调试输出状态，不操作 IMU 或 I2C。 */
  last_sample_count = IMU_sample_count;
  last_ready = IMU_ready;
  last_status_ms = HAL_GetTick();
  Printf_IMU_Status();
}

void Printf_Process(void)
{
  uint32_t now = HAL_GetTick();

  if (IMU_ready && (IMU_sample_count != last_sample_count))
  {
    last_sample_count = IMU_sample_count;
    /* 只打印 IMU 模块已经采集的数据，不触发读取。 */
    printf("a=%d,%d,%d g=%d,%d,%d t=%d mag=%u,%d,%d,%d\r\n",
           IMU_data.ax, IMU_data.ay, IMU_data.az,
           IMU_data.gx, IMU_data.gy, IMU_data.gz,
           IMU_data.temperature, IMU_data.mag_valid,
           IMU_data.mx, IMU_data.my, IMU_data.mz);
  }
  if ((IMU_ready != last_ready) ||
      ((!IMU_ready) && ((uint32_t)(now - last_status_ms) >= 1000U)))
  {
    last_ready = IMU_ready;
    last_status_ms = now;
    Printf_IMU_Status();
  }
}

/* 姿态量四舍五入到百分位，避免浮点截断把 0.56° 显示成 55。 */
static long Printf_X100(float value)
{
  return (long)(value * 100.0f + (value < 0.0f ? -0.5f : 0.5f));
}

void Printf_MotorInit(void)
{
  printf("motor,err,angle_err_x100,gyro_err_x100,A_pwm,B_pwm,A_cps,B_cps,sync_pwm,"
         "ms,P_pwm,I_pwm,D_pwm,avg_cps,target_x100,speed_i_x100\r\n");
  motor_print_ms = HAL_GetTick();
}

void Printf_MotorProcess(void)
{
  static char line[160];
  static uint8_t last_motor, last_fault;
  static uint32_t last_motor_sample;
  const PID_Terms_t *pid;
  static uint16_t pos, length;
  uint32_t now;
  uint8_t handset;
  long pa, pb, average;
  int size;

  if (!ESP8266_IsReady()) return;
  /* 每轮主循环只发一个字节，留出时间处理 TIM4 节拍和按键。 */
  if (pos < length)
  {
    if (ESP8266_Send((const uint8_t *)&line[pos], 1U) == HAL_OK) pos++;
    else pos = length;  /* 发送失败，丢弃本行剩余部分。 */
    return;
  }
  /* 等待零偏校准完成，初始化故障仍要上报。 */
  if (!control_ready && !control_fault_code) return;
  now = HAL_GetTick();
  handset = Remote_Seen();
  /* 10 ms 一拍：遥控器每 10 拍、电脑每 2 拍。启停或故障变化立即报告。 */
  if (last_motor == control_motor_enabled && last_fault == control_fault_code)
  {
    if (control_motor_enabled)
    {
      if ((uint32_t)(IMU_sample_count - last_motor_sample) < (handset ? 10U : 2U)) return;
    }
    else if ((uint32_t)(now - motor_print_ms) < 500U) return;
  }
  last_motor_sample = IMU_sample_count;
  last_motor = control_motor_enabled;
  last_fault = control_fault_code;
  motor_print_ms = now;

  average = (long)((control_motor_a.speed_cps + control_motor_b.speed_cps) * 0.5f);
  if (handset)
  {
    /* S,电机使能,故障码,实际倾角×100,两轮平均速度。按键由遥控器本地显示。 */
    size = snprintf(line, sizeof(line), "S,%u,%u,%ld,%ld\r\n",
                    (unsigned int)control_motor_enabled, (unsigned int)control_fault_code,
                    Printf_X100(control_angle_deg), average);
  }
  else
  {
    /* 误差按 IMU 坐标取实际值减目标值，目标角速度为 0。
     * A/B 为同步环单拍速度，avg 为速度外环最近 5 拍的反馈。
     * P、I、D 已包含驱动方向；速度积分换到与目标角一致的 IMU 坐标。 */
    pid = PID_GetTerms();
    pa = (long)control_motor_a.pwm_command;
    pb = (long)control_motor_b.pwm_command;
    size = snprintf(line, sizeof(line),
           "%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
           (unsigned int)control_motor_enabled, (unsigned int)control_fault_code,
           Printf_X100(control_angle_deg - control_target_angle_deg),
           Printf_X100(control_gyro_dps), pa, pb,
           (long)control_motor_a.encoder.speed_cps,
           (long)control_motor_b.encoder.speed_cps, pa - pb,
           (unsigned long)now, (long)pid->p_pwm, (long)pid->i_pwm, (long)pid->d_pwm,
           average,
           Printf_X100(control_target_angle_deg),
           Printf_X100(BALANCE_DRIVE_SIGN * pid->speed_i_deg));
  }
  pos = 0U;
  length = (size > 0 && size < (int)sizeof(line)) ? (uint16_t)size : 0U;
}
