#ifndef PHC_REMOTE_H
#define PHC_REMOTE_H
#include <stdint.h>

/* 仅改这里即可调遥控手感。cps = 编码器计数/秒，转向值是两轮的完整速度差。 */
#define REMOTE_FORWARD_CPS  1100.0f  /* 前进目标平均轮速 */
#define REMOTE_BACKWARD_CPS -1300.0f /* 后退目标平均轮速，直接填写负值 */
#define REMOTE_LEFT_CPS    -1500.0f  /* 假设 A 左 B 右，左转时 A-B 为负；反向则改正 */

void Remote_Init(void);
uint8_t Remote_Seen(void);  /* 本次初始化后是否收到过合法遥控帧，仅用于选择回传格式 */
void Remote_Reset(void);
void Remote_GetTargets(float *speed_cps, float *diff_cps);

#endif
