#ifndef PHC_I2C_H
#define PHC_I2C_H

#include "main.h"

extern I2C_HandleTypeDef hi2c2;

/* I2C2：PB10=SCL、PB11=SDA，标准模式 100 kHz。 */
void MX_I2C2_Init(void);
HAL_StatusTypeDef I2C_Read(uint8_t address7, uint8_t reg, uint8_t *data, uint16_t size);
HAL_StatusTypeDef I2C_WriteByte(uint8_t address7, uint8_t reg, uint8_t value);
/* 仅用于接线诊断：探测 7 位地址是否应答。 */
HAL_StatusTypeDef I2C_Probe(uint8_t address7);
/* SDA 被从机锁低时，最多发送 9 个时钟并产生 STOP。 */
HAL_StatusTypeDef I2C_Recover(void);

#endif
