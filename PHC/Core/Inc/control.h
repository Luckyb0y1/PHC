#ifndef CONTROL_H
#define CONTROL_H

#include "encoder.h"
#include "pid.h"

/* 上电默认关闭电机；PA4 按键经 key.c 消抖后切换使能。 */
/* IMU 安装方向：control.c 用 ax/az 算倾角、用 gy 算角速度。
 * 手持车身前倾时，两者变化方向应一致；若相反，检查实际安装轴并调整符号。
 * DRIVE_SIGN 改变两轮共同的控制方向；当前按实测反转为 -1。
 * 每个电机的接线方向仍可在 control.c 单独调整。
 */
#define BALANCE_ANGLE_SIGN  1.0f
#define BALANCE_GYRO_SIGN   1.0f
#define BALANCE_DRIVE_SIGN -1.0f
/* 固定机械平衡点，单位度。上电的 1 秒校准只求陀螺仪零偏，不会自动设置此值。
 * 待机时把车扶到机械平衡位置，CSV 的 angle_err_x100 应接近 0。
 */
#define BALANCE_ZERO_DEG -0.5f

/* control.c 持有两路电机状态：encoder 由 TIM3/TIM1 采集；
 * printf.c 读取这两个结构体，显示同步环使用的单拍轮速和混合后的 PWM。
 */
typedef struct
{
  Encoder_t encoder;
  float speed_cps;    /* VA 或 VB：最近 5 拍的总计数 / 总秒数 */
  float pwm_command;  /* 共同 PWM 加减一半同步修正，带方向 */
} ControlMotor_t;

extern ControlMotor_t control_motor_a, control_motor_b;
/* 姿态单位度、角速度单位度/秒；目标角 = 固定机械零点 + 速度环修正（IMU 坐标）。 */
extern float control_angle_deg, control_gyro_dps, control_target_angle_deg;
/* ready 表示零偏校准完成。
 * 倾倒故障可在扶回零点附近后按键清除；IMU/采样故障仍需复位排查。
 */
extern uint8_t control_ready, control_fault, control_motor_enabled;
/* 故障原因：1=IMU 初始化失败，2=运行中 I2C 读取失败，3=控制周期超时，4=倾倒。 */
extern uint8_t control_fault_code;

/* 在 IMU、GPIO、TIM1/2/3 初始化后调用：启动编码器和 PWM 外设，但保持 STBY=0。 */
HAL_StatusTypeDef Control_Init(void);
/* 按键事件：运行中停机；倾倒后扶正并按键可重新使能。 */
void Control_ToggleEnable(void);
/* main.c 在 TIM4 的 10 ms 节拍到来时调用：采样 -> 姿态 -> PID -> 双轮 PWM。 */
void Control_Process(void);

#endif
