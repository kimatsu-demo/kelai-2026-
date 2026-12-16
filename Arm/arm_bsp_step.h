#ifndef ARM_BSP_STEP_H                   // 防止 arm_bsp_step.h 被重复包含
#define ARM_BSP_STEP_H                   // 定义包含守卫宏

#include <stdint.h>                      // 引入 int8_t 等固定宽度类型

/* =========================================================
 * N20 丝杆电机（抓夹）
 * CubeMX（kelai.ioc）引脚分配：
 *   N20_IN1 -> PE7  GPIO_Output，初始低电平
 *   N20_IN2 -> PE8  GPIO_Output，初始低电平
 * 两路均为普通 GPIO 输出，这里直接用电平控制 H 桥方向，
 * 不使用定时器 PWM，也不需要软件 PWM。
 * ========================================================= */
#define ARM_N20_DIR_STOP           0     // 停止
#define ARM_N20_DIR_FORWARD       (+1)   // 正转（默认夹紧方向）
#define ARM_N20_DIR_REVERSE       (-1)   // 反转（默认松开方向）

void ArmStep_Init(void);                 // 初始化 N20 引脚，电机停止
void ArmStep_SetDir(int8_t dir);         // 设置方向：>0 正转，<0 反转，0 停止
void ArmStep_Stop(void);                 // 停止（IN1=IN2=低电平）
int8_t ArmStep_GetDir(void);             // 读取当前方向

#endif                                   // 结束 ARM_BSP_STEP_H 的包含守卫
