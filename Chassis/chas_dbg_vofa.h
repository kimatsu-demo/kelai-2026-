#ifndef CHAS_DBG_VOFA_H                   // 防止头文件重复包含
#define CHAS_DBG_VOFA_H                   // 定义包含守卫宏

#include "main.h"                         // 引入 UART_HandleTypeDef
#include <stdint.h>                       // 引入整数类型

void Vofa_Init(UART_HandleTypeDef *huart); // 绑定 VOFA 使用的串口
void Vofa_SendFloats(const float *data, uint8_t count); // 发送 count 个 float
void Vofa_SendChassis(float vx,            // 前后速度
                      float vy,            // 左右速度
                      float wz,            // 自转角速度
                      const float target_rpm[4], // 目标 RPM
                      const float actual_rpm[4], // 实际 RPM
                      const float pwm[4]); // PWM

#endif                                    // 结束 CHAS_DBG_VOFA_H
