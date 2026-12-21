#ifndef PRINTF_H
#define PRINTF_H

/* 调试链路：control.c 保存最新采样结果 -> printf.c 格式化 ->
 * ESP8266.c 将字节送到 USART2 PA2/PA3（115200、8N1）-> 电脑或遥控器。
 * 不调用这里的函数也能运行 IMU 采集和平衡控制。
 */
/* 可选 IMU 调试输出：USART2 初始化完成后调用，不初始化或控制 IMU。 */
void Printf_Init(void);

/* 可选调试输出：只打印 IMU 模块已采集的数据和状态。 */
void Printf_Process(void);

/* 在 main.c 初始化后调用一次：打印一行 CSV 列名，不启动电机。 */
void Printf_MotorInit(void);

/* 在主循环中调用：运行时电脑每 20 ms 收调试数据，遥控器每 100 ms 收状态，停机每 500 ms。 */
void Printf_MotorProcess(void);

#endif
