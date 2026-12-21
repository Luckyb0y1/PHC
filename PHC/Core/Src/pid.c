#include "pid.h"

/* 三环试调初值。某环的 Kp、Ki 都设为 0 即可单独排除该 PI 的影响。
 * 所有积分按实测秒数计算；速度单位 cps = 编码器计数/秒。
 */
/* ① 直立内环：每 10 ms 根据倾角和角速度直接计算共同 PWM。 */
#define BALANCE_ANGLE_KP    320.0f  /* PWM/度：偏离越多，追赶越快 */
#define BALANCE_ANGLE_KD      15.f  /* PWM/(度/秒)：回正时提供阻尼 */
#define BALANCE_ANGLE_KI     600.0f  /* PWM/(度·秒)：仅在积分窗口内累积 */
#define BALANCE_I_WINDOW_DEG  2.f  /* 只在动态目标角附近累积 */
#define BALANCE_I_LIMIT_PWM 200.0f

/* ② 速度外环：前后键给定平均轮速，输出限于机械零点附近 ±SPEED_LIMIT_DEG。 */
#define SPEED_KP              0.003f  /* 度/cps：比例项按平均轮速误差修正目标角 */
#define SPEED_KI              0.0043f  /* 度/(cps·秒) */
#define SPEED_I_LIMIT_DEG     0.8f  /* 速度积分对目标角的最大修正（度） */
#define SPEED_LIMIT_DEG       15.0f

/* ③ 同步环：左右键给定 A-B，直行时为 0，差分限幅 ±300，即单轮最多修正 ±150。 */
#define SYNC_KP               0.4f /* 比例项产生两轮 PWM 差，由两轮平分 */
#define SYNC_KI               0.1f /* PWM/(cps·秒)：持续相差 400 cps 时，每 10 ms 累计 0.4 个差分 PWM */
#define SYNC_I_LIMIT_PWM    150.0f
#define SYNC_LIMIT_PWM      300.0f

/* 各环的积分已乘 Ki，单位与各自的输出相同，彼此独立。 */
static PID_Terms_t terms;
static float sync_i_pwm;

static float Clamp(float value, float limit)
{
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return value;
}

/* base 是本次比例项（直立环还含 D）。输出饱和时，只允许积分往回退。 */
static float AddIntegral(float base, float *integral, float increment,
                         float i_limit, float out_limit)
{
  float next = Clamp(*integral + increment, i_limit);
  if ((base + next <= out_limit || increment < 0.0f) &&
      (base + next >= -out_limit || increment > 0.0f))
    *integral = next;
  return Clamp(base + *integral, out_limit);
}

void PID_Reset(void)
{
  terms.p_pwm = terms.i_pwm = terms.d_pwm = 0.0f;
  terms.speed_i_deg = sync_i_pwm = 0.0f;
}

float SpeedPI_Update(float target_cps, float average_cps, float dt_s)
{
  /* 平均轮速跟踪前后键给定；松键时按原算法抑制溜车。 */
  float error = target_cps - average_cps;
  return AddIntegral(SPEED_KP * error, &terms.speed_i_deg, SPEED_KI * error * dt_s,
                     SPEED_I_LIMIT_DEG, SPEED_LIMIT_DEG);
}

float SyncPI_Update(float target_diff_cps, float difference_cps, float dt_s, float available_pwm)
{
  /* 转向时跟踪给定差速，直行时恢复两轮同步。余量不足时限制积分。 */
  float error = target_diff_cps - difference_cps;
  float limit = available_pwm < SYNC_LIMIT_PWM ? available_pwm : SYNC_LIMIT_PWM;
  return AddIntegral(SYNC_KP * error, &sync_i_pwm, SYNC_KI * error * dt_s,
                     SYNC_I_LIMIT_PWM, limit);
}

float BalancePID_Update(float angle_error_deg, float gyro_dps, float dt_s)
{
  /* D 直接使用陀螺仪角速度，速度外环改变目标角时不会产生微分突跳。 */
  float pd;
  terms.p_pwm = BALANCE_ANGLE_KP * angle_error_deg;
  terms.d_pwm = BALANCE_ANGLE_KD * gyro_dps;
  pd = terms.p_pwm + terms.d_pwm;
  if (angle_error_deg < -BALANCE_I_WINDOW_DEG || angle_error_deg > BALANCE_I_WINDOW_DEG)
  {
    terms.i_pwm = 0.0f;
    return Clamp(pd, PWM_LIMIT);
  }
  return AddIntegral(pd, &terms.i_pwm, BALANCE_ANGLE_KI * angle_error_deg * dt_s,
                     BALANCE_I_LIMIT_PWM, PWM_LIMIT);
}

const PID_Terms_t *PID_GetTerms(void)
{
  return &terms;
}
