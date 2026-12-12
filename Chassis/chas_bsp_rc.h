#ifndef CHAS_BSP_RC_H                      // 防止头文件重复包含
#define CHAS_BSP_RC_H                      // 定义包含守卫宏

#include <stdint.h>                        // 引入整数类型
#include "common_config.h"                 // 引入 RC_Data_t、g_rc、超时参数

void ChasRC_Init(void);                    // 初始化 NRF24L01
void ChasRC_Task(void);                    // 20ms 调用一次，收包并更新 g_rc

uint8_t ChasRC_GetKey(void);               // 读取并清空一次键码
int16_t ChasRC_GetLH(void);                // 左摇杆横向
int16_t ChasRC_GetLV(void);                // 左摇杆纵向
int16_t ChasRC_GetRH(void);                // 右摇杆横向
int16_t ChasRC_GetRV(void);                // 右摇杆纵向
uint8_t ChasRC_IsOnline(void);             // 遥控是否在线

#endif                                     // 结束 CHAS_BSP_RC_H
