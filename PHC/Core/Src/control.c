#include "control.h"
#include "remote.h"
#include "IMU.h"
#include "I2C.h"
#include "main.h"
#include "tim.h"
#include <math.h>

/* TIM4 标称 10 ms；实际间隔过长意味着姿态数据过期，立即停机。
 * 倾倒阈值相对 BALANCE_ZERO_DEG；滤波系数越接近 1，越依赖陀螺仪积分。
 */
#define CONTROL_MAX_GAP_MS 25U
#define SPEED_TICKS 5U             /* 5 个 TIM4 节拍测一次轮速，约 50 ms */
#define CONTROL_FALL_ANGLE_DEG 30.0f
#define CONTROL_CAL_SAMPLES 100U   /* 100 次 × 10 ms：上电静止校准约 1 秒 */
#define CONTROL_FILTER_GYRO 0.98f
/* 倾倒后按键重启须先扶到零点附近，避免刚使能就再次撞上 30° 停机阈值。 */
#define CONTROL_RESTART_ANGLE_DEG 10.0f
/* 电机安装方向改变后，驱动与编码器符号成对反转，保持速度环负反馈。 */
#define MOTOR_A_ENCODER_SIGN -1
#define MOTOR_B_ENCODER_SIGN  1
#define MOTOR_A_DRIVE_SIGN    1
#define MOTOR_B_DRIVE_SIGN    1

/* 对外提供最近一次控制结果，printf.c 只读取这些量，不参与控制。 */
ControlMotor_t control_motor_a, control_motor_b;
float control_angle_deg, control_gyro_dps, control_target_angle_deg;
uint8_t control_ready, control_fault, control_motor_enabled;
uint8_t control_fault_code;
/* 直立和同步每拍运行，平均速度外环每 5 拍更新一次目标角。 */
static int32_t counts_a, counts_b;
static uint32_t speed_ms, speed_ticks;
static uint32_t last_ms;
static uint8_t first_tick;
static float gyro_bias, gyro_sum;
static uint16_t cal_count;

/* 把 pid.c 的有符号 PWM 换成 TB6612 的方向脚和 TIM2 占空比。
 * 两路调用分别传入 A/B 的引脚和通道；改方向前先清 PWM，避免切换瞬间误驱动。
 */
static void Control_Motor(uint32_t channel, uint16_t in1, uint16_t in2,
                          float pwm, int8_t sign)
{
  uint32_t pulse;
  pwm *= sign;
  pulse = (uint32_t)(pwm < 0.0f ? -pwm : pwm);
  __HAL_TIM_SET_COMPARE(&htim2, channel, 0U);
  HAL_GPIO_WritePin(GPIOB, in1 | in2, GPIO_PIN_RESET);
  if (pulse == 0U) return;
  HAL_GPIO_WritePin(GPIOB, pwm > 0.0f ? in1 : in2, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim2, channel, pulse);
}

/* 启停时丢弃上一次的积分、轮速窗口和差分命令，第一拍从机械零点开始。 */
static void Control_ResetLoops(void)
{
  PID_Reset();
  Remote_Reset();
  control_target_angle_deg = BALANCE_ZERO_DEG;
  counts_a = counts_b = 0;
  speed_ms = speed_ticks = 0U;
  control_motor_a.speed_cps = control_motor_b.speed_cps = 0.0f;
}

static void Control_Stop(void)
{
  /* 故障时两路 PWM 清零，再将 STBY 拉低；同时把日志中的命令值清零。 */
  Control_Motor(TIM_CHANNEL_1, AIN1_Pin, AIN2_Pin, 0.0f, 1);
  Control_Motor(TIM_CHANNEL_2, BIN1_Pin, BIN2_Pin, 0.0f, 1);
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);
  control_motor_a.pwm_command = 0.0f;
  control_motor_b.pwm_command = 0.0f;
  control_motor_enabled = 0U;
  Control_ResetLoops();
}

HAL_StatusTypeDef Control_Init(void)
{
  /* main.c 已初始化 TIM1/2/3；TIM3 读 A 编码器、TIM1 读 B 编码器，
   * TIM2_CH1/CH2 输出 A/B PWM。启动外设后仍保持 TB6612 待机。
   */
  Control_Stop();
  if (Encoder_Start(&control_motor_a.encoder, &htim3,
                    MOTOR_A_ENCODER_SIGN) != HAL_OK) return HAL_ERROR;
  if (Encoder_Start(&control_motor_b.encoder, &htim1,
                    MOTOR_B_ENCODER_SIGN) != HAL_OK) return HAL_ERROR;
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) return HAL_ERROR;
  if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2) != HAL_OK) return HAL_ERROR;
  control_ready = 0U;
  control_fault = 0U;
  control_fault_code = 0U;
  cal_count = 0U;
  gyro_sum = 0.0f;
  last_ms = HAL_GetTick();
  first_tick = 1U;
  return HAL_OK;
}

void Control_ToggleEnable(void)
{
  /* 运行中按键立即停机；停机时须扶回零点附近且车身基本静止才允许再启动。 */
  if (control_motor_enabled)
  {
    Control_Stop();
  }
  else if (control_ready && IMU_ready &&
           (control_fault_code == 0U || control_fault_code == 4U) &&
           fabsf(control_angle_deg - BALANCE_ZERO_DEG) < CONTROL_RESTART_ANGLE_DEG &&
           fabsf(control_gyro_dps) < 20.0f)
  {
    /* 只清除倾倒故障；I2C 或节拍故障不能靠按键绕过。 */
    control_fault = 0U;
    control_fault_code = 0U;
    /* 重新记录硬件计数起点，避免把停机时手拨轮子的位移带入第一组反馈。 */
    Encoder_Zero(&control_motor_a.encoder);
    Encoder_Zero(&control_motor_b.encoder);
    Control_ResetLoops();
    control_motor_enabled = 1U;
  }
}

/* encoder.c 已统一两轮方向。累加 5 拍计数再除以总时间：
 * 例如 50 ms 内走了 12 个计数，VA = 12 / 0.05 = 240 cps。
 * 返回 0 表示窗口还没满，只有平均速度外环需要等待。
 */
static float Control_SampleSpeed(uint32_t elapsed_ms)
{
  float dt_s;
  Encoder_Update(&control_motor_a.encoder, elapsed_ms);
  Encoder_Update(&control_motor_b.encoder, elapsed_ms);
  counts_a += control_motor_a.encoder.delta;
  counts_b += control_motor_b.encoder.delta;
  speed_ms += elapsed_ms;
  if (++speed_ticks < SPEED_TICKS) return 0.0f;

  dt_s = (float)speed_ms / 1000.0f;
  control_motor_a.speed_cps = (float)counts_a * 1000.0f / speed_ms;
  control_motor_b.speed_cps = (float)counts_b * 1000.0f / speed_ms;
  counts_a = counts_b = 0;
  speed_ms = speed_ticks = 0U;
  return dt_s;
}

/* 速度环给直立环设目标角；同步环只调左右轮的差值。三个环的增益在 pid.c。 */
static void Control_RunLoops(float dt_s, float speed_dt_s)
{
  float va = control_motor_a.speed_cps, vb = control_motor_b.speed_cps;
  float common, margin, half_diff, diff_cps;

  float speed_target, diff_target;
  Remote_GetTargets(&speed_target, &diff_target);

  /* ① 前后键改变平均轮速目标，松键回到 0。速度 PI 的输出换到 IMU 坐标。
   * 本车正向行驶对应 IMU 角度减小，因此正向溜车时目标角要高于机械零点。
   */
  if (speed_dt_s > 0.0f)
    control_target_angle_deg = BALANCE_ZERO_DEG + BALANCE_DRIVE_SIGN *
      SpeedPI_Update(speed_target, (va + vb) * 0.5f, speed_dt_s);

  /* ② 直立内环：每 10 ms 都重新计算。车向哪边倒，两轮就向哪边追。 */
  common = BalancePID_Update(BALANCE_DRIVE_SIGN * (control_angle_deg - control_target_angle_deg),
                             BALANCE_DRIVE_SIGN * control_gyro_dps, dt_s);

  /* ③ 同步环直接用本拍编码器速度，起步或换向时不等 5 拍平均值。
   * 实际 A-B 超过转向目标则减 A、加 B，松开转向键恢复同步。PI 内部按两倍单轮余量限幅，平分后保留共同 PWM。
   */
  diff_cps = control_motor_a.encoder.speed_cps - control_motor_b.encoder.speed_cps;
  margin = PWM_LIMIT - fabsf(common);
  half_diff = 0.5f * SyncPI_Update(diff_target, diff_cps, dt_s, 2.0f * margin);
  control_motor_a.pwm_command = common + half_diff;
  control_motor_b.pwm_command = common - half_diff;

  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
  Control_Motor(TIM_CHANNEL_1, AIN1_Pin, AIN2_Pin, control_motor_a.pwm_command, MOTOR_A_DRIVE_SIGN);
  Control_Motor(TIM_CHANNEL_2, BIN1_Pin, BIN2_Pin, control_motor_b.pwm_command, MOTOR_B_DRIVE_SIGN);
}

void Control_Process(void)
{
  /* main.c 每次取得 TIM4 节拍后调用：采样、估角、计算 PID 并更新 PWM。 */
  IMU_Data_t imu;
  float accel_angle, dt_s, speed_dt_s;
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - last_ms;
  /* TIM4 刚启动后的第一拍可能不足完整周期，按标称 10 ms 启动滤波。 */
  if (first_tick) { elapsed = 10U; first_tick = 0U; }
  if (elapsed == 0U) return; /* 同一毫秒内重复取到节拍，不重复积分。 */
  last_ms = now;
  dt_s = (float)elapsed / 1000.0f;

  /* IMU 或周期故障保持锁定；倾倒故障可在扶正后由按键清除。 */
  if (!IMU_ready || elapsed > CONTROL_MAX_GAP_MS)
  {
    control_fault = 1U;
    /* 传感器或节拍故障优先于之前的倾倒记录，禁止按键绕过。 */
    if (!control_fault_code || control_fault_code == 4U)
      control_fault_code = !IMU_ready ? 1U : 3U;
    Control_Stop();
    return;
  }
  if (IMU_Read(&imu) != HAL_OK)
  {
    /* 保留 HAL 错误码；后续即使再次调用，也不覆盖最初的失败原因。 */
    if (!control_fault_code || control_fault_code == 4U)
    {
      control_fault_code = 2U;
      IMU_i2c_status = HAL_ERROR;
      IMU_i2c_error = HAL_I2C_GetError(&hi2c2);
    }
    control_fault = 1U;
    IMU_ready = 0U;
    Control_Stop();
    return;
  }
  /* 待机也更新轮速，方便不开电机就能手拨检查编码器方向。 */
  speed_dt_s = Control_SampleSpeed(elapsed);
  /* IMU.c 负责 I2C 寄存器读取；这里保存快照，供无线日志观察同一批数据。 */
  IMU_data = imu;
  IMU_sample_count++;
  /* 按当前安装方向，直立时 az 为负，前后倾斜改变 ax。
   * 用 atan2 求重力方向，再和下方 gy 的积分做互补滤波。
   */
  accel_angle = BALANCE_ANGLE_SIGN *
                atan2f((float)imu.ax, -(float)imu.az) * 57.29578f;
  if (cal_count < CONTROL_CAL_SAMPLES)
  {
    /* 静止时平均 gy，消除陀螺仪静态偏置。到第 100 次才把加速度角
     * 用作互补滤波初值；这里不根据开机姿势改变 BALANCE_ZERO_DEG。
     */
    gyro_sum += (float)imu.gy / 131.0f;
    cal_count++;
    if (cal_count == CONTROL_CAL_SAMPLES)
    {
      gyro_bias = gyro_sum / CONTROL_CAL_SAMPLES;
      control_angle_deg = accel_angle;
      control_ready = 1U;
    }
    return;
  }

  control_gyro_dps = BALANCE_GYRO_SIGN *
                     ((float)imu.gy / 131.0f - gyro_bias);
  /* 互补滤波：陀螺仪角速度积分响应快，加速度角长期不漂移。
   * ±250°/s 档位下 gy/131 得到度/秒；积分必须乘实测 dt（秒）。
   */
  control_angle_deg = CONTROL_FILTER_GYRO *
    (control_angle_deg + control_gyro_dps * dt_s) +
    (1.0f - CONTROL_FILTER_GYRO) * accel_angle;
  /* 保护只看固定机械零点。动态目标不能改变保护范围，倾倒也不能覆盖节拍故障。 */
  if (!control_fault && fabsf(control_angle_deg - BALANCE_ZERO_DEG) > CONTROL_FALL_ANGLE_DEG)
  {
    control_fault = 1U;
    control_fault_code = 4U;
    Control_Stop();
  }
  /* 停机后继续估角和测速，扶正后必须重新按 PA4，等待期间不积累误差。 */
  if (control_motor_enabled && !control_fault)
    Control_RunLoops(dt_s, speed_dt_s);
}
