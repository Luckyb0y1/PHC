#ifndef PHC_IMU_H
#define PHC_IMU_H

#include "main.h"

typedef struct
{
  int16_t ax, ay, az;       /* 原始加速度：±2 g，16384 LSB/g；control.c 用 ax/az 算倾角 */
  int16_t gx, gy, gz;       /* 原始角速度：±250 °/s，131 LSB/(°/s)；control.c 用 gy 算倾倒速度 */
  int16_t temperature;      /* 温度原始值：°C = temperature/333.87 + 21 */
  int16_t mx, my, mz;       /* 磁力计原始值：AK8963，16 位，需另做校准 */
  uint8_t mag_valid;        /* 本次磁力计采样有效 */
} IMU_Data_t;

extern uint8_t IMU_mpu_id;
extern uint8_t IMU_mag_id;
extern uint8_t IMU_mpu_addr;  /* 自动识别的 MPU 7 位地址，失败时为 0 */
extern uint8_t IMU_id68, IMU_id69; /* 两个地址各自读到的 WHO_AM_I */
extern uint8_t IMU_fail_step; /* 0=正常，1=读 ID，2~6=配置寄存器，7=磁力计 */
extern uint32_t IMU_i2c_error; /* 初始化失败时的 HAL 错误码 */
extern HAL_StatusTypeDef IMU_i2c_status;
extern IMU_Data_t IMU_data;   /* 最近一次成功读取的数据 */
extern uint8_t IMU_ready;    /* 1=已初始化且最近一次读取成功 */
extern uint32_t IMU_sample_count; /* 成功读取次数，供调试打印判断新数据 */
extern uint8_t IMU_bus_before_scl, IMU_bus_before_sda, IMU_bus_recovered;

/* main.c 上电时调用：识别六轴芯片并设为 ±2 g、±250°/s。
 * 磁力计缺失不影响两轮平衡；机械平衡点由 control.h 固定设置。
 */
HAL_StatusTypeDef IMU_Init(void);
/* control.c 每个 TIM4 节拍调用：经 I2C2 一次读出同批 ax/ay/az 和 gx/gy/gz。
 * 只返回原始采样；角度估计、静态零偏校准和 PID 均在 control.c/pid.c。
 */
HAL_StatusTypeDef IMU_Read(IMU_Data_t *data);
/* 旧的独立调试轮询接口；平衡控制在 TIM4 节拍中直接调用 IMU_Read。 */
void IMU_Process(void);

#endif
