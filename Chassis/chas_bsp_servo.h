#ifndef CHAS_BSP_SERVO_H                    // 防止头文件重复包含
#define CHAS_BSP_SERVO_H                    // 定义包含守卫宏

#include <stdint.h>                         // 引入 uint8_t、int16_t 等类型

/* =========================================================
 * 四个轮腿舵机编号
 * ========================================================= */
typedef enum {                              // 枚举四个轮腿舵机
    CHAS_SERVO_FL = 0,                      // 下标 0：左前轮腿
    CHAS_SERVO_FR,                          // 下标 1：右前轮腿
    CHAS_SERVO_RL,                          // 下标 2：左后轮腿
    CHAS_SERVO_RR,                          // 下标 3：右后轮腿
    CHAS_SERVO_COUNT                        // 舵机总数，值为 4
} ChasServoId_t;                            // 枚举类型名

void ChasServo_Init(void);                  // 初始化四路 50Hz PWM
void ChasServo_SetAngle(uint8_t id, int16_t angle); // 设置目标角度 0..180
void ChasServo_Task(void);                  // 20ms 调用一次，执行缓动
void ChasServo_Hold(uint8_t id);            // 目标角改为当前角，立即停住
uint8_t ChasServo_IsSettled(void);          // 四路是否都到达目标
int16_t ChasServo_GetAngle(uint8_t id);     // 读取当前角度

#endif                                      // 结束 CHAS_BSP_SERVO_H
