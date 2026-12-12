#ifndef CHAS_BSP_MOTOR_H                    // 防止本头文件被重复包含
#define CHAS_BSP_MOTOR_H                    // 定义包含守卫宏

#include <stdint.h>                         // 引入 int16_t、int32_t、uint8_t 等类型

/* =========================================================
 * 电机编号
 * 顺序必须和运动学、PID、编码器数组完全一致
 * ========================================================= */
typedef enum {                              // 枚举四个电机下标
    CHAS_MOTOR_FL = 0,                      // 下标 0：左前电机
    CHAS_MOTOR_FR,                          // 下标 1：右前电机
    CHAS_MOTOR_RL,                          // 下标 2：左后电机
    CHAS_MOTOR_RR,                          // 下标 3：右后电机
    CHAS_MOTOR_COUNT                        // 电机总数，值为 4
} ChasMotorId_t;                            // 枚举类型名

/* =========================================================
 * 初始化
 * 启动 TIM1/TIM8 的 8 路 PWM，启动 TIM2–TIM5 编码器
 * ========================================================= */
void ChasMotor_Init(void);                  // 初始化电机 PWM 和编码器

/* =========================================================
 * 设置单个电机输出
 * id：CHAS_MOTOR_FL/FR/RL/RR
 * cmd：-1000..1000
 *   >0：正转，IN1 输出 PWM，IN2=0
 *   <0：反转，IN1=0，IN2 输出 PWM
 *   =0：滑行，IN1=0，IN2=0
 * ========================================================= */
void ChasMotor_Set(uint8_t id, int16_t cmd); // 设置指定电机的 PWM 和方向

/* =========================================================
 * 停止/刹车
 * ========================================================= */
void ChasMotor_StopAll(void);               // 四轮滑行停止：IN1=0，IN2=0
void ChasMotor_BrakeAll(void);              // 四轮刹车：IN1=1，IN2=1
void ChasMotor_CoastAll(void);              // 四轮滑行：IN1=0，IN2=0

/* =========================================================
 * 编码器
 * ========================================================= */
void ChasEncoder_Init(void);                // 启动 TIM2–TIM5 编码器模式
int32_t ChasEncoder_GetDelta(uint8_t id);   // 读取并清零本次编码器增量
float ChasEncoder_GetRPM(uint8_t id, float dt_s); // 编码器增量转 RPM
float ChasEncoder_GetMps(uint8_t id, float dt_s); // 编码器增量转线速度 m/s
void ChasEncoder_ResetAll(void);            // 四路编码器计数清零

#endif                                      // 结束 CHAS_BSP_MOTOR_H
