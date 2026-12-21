#ifndef KEY_H
#define KEY_H

#include "main.h"

/* PA4 内部上拉，按键另一端接 GND；低电平持续 20 ms 才算按下。 */
void Key_Init(void);
uint8_t Key_Pressed(void); /* 每次稳定按下只返回一次 1，松开后才可再次触发。 */

#endif
