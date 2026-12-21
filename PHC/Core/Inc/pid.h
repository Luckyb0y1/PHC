#ifndef PID_H
#define PID_H

/* 直立优先：control.c 只用共同 PWM 剩余的余量做左右轮差速修正。 */
#define PWM_LIMIT 2520.0f  /* TIM2 每周期 3600 计数，单轮最大占空比 70% */

/* 启停或故障时同时清除三个环的历史积分。 */
void PID_Reset(void);

/* 每 50 ms：速度 PI 返回沿正向行驶方向的倾角修正量（度）。 */
float SpeedPI_Update(float target_cps, float average_cps, float dt_s);
/* 每 10 ms：同步 PI 返回限幅后的完整 PWM 差值，control.c 给 A 加一半、B 减一半。 */
float SyncPI_Update(float target_diff_cps, float difference_cps, float dt_s, float available_pwm);

/* 每 10 ms：control.c 已将角度误差和角速度统一到电机正方向。
 * 直立环直接输出两轮共同 PWM，积分项也以 PWM 计数为单位。
 */
float BalancePID_Update(float angle_error_deg, float gyro_dps, float dt_s);

/* 最近一拍的实际分量，供 printf.c 只读。速度积分为转换到 IMU 坐标前的角度。 */
typedef struct
{
  float p_pwm, i_pwm, d_pwm;
  float speed_i_deg;
} PID_Terms_t;
const PID_Terms_t *PID_GetTerms(void);

#endif
