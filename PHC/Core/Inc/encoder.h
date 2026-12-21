#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

typedef struct
{
  TIM_HandleTypeDef *timer;  /* 对应的编码器定时器：电机 A 为 TIM3，电机 B 为 TIM1 */
  uint16_t previous;        /* 上一次采样时的 16 位计数器值 */
  int32_t position;         /* 从启动或清零起累计的有符号计数 */
  int32_t delta;            /* 最近一次采样周期内的有符号计数变化 */
  float speed_cps;          /* 速度，单位：正交编码器计数/秒 */
  int8_t direction;         /* 方向校正：+1 或 -1 */
} Encoder_t;

/* Control_Init 分别传入 TIM3（A 轮）和 TIM1（B 轮），启动两相计数；
 * direction 把两个编码器的正方向统一为车轮前进，便于速度 PI 取平均。
 */
HAL_StatusTypeDef Encoder_Start(Encoder_t *encoder, TIM_HandleTypeDef *timer,
                                int8_t direction);
/* Control_Process 每个 TIM4 节拍调用：按实测间隔更新增量和 cps；
 * 同步环使用本拍速度差；平均速度外环使用 5 拍累计计数。
 */
void Encoder_Update(Encoder_t *encoder, uint32_t elapsed_ms);
/* 将软件累计位置清零，不修改硬件定时器计数器。 */
void Encoder_Zero(Encoder_t *encoder);

#endif
