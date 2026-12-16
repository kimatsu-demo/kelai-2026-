#include "arm_bsp_step.h"                // 引入本模块头文件
#include "main.h"                          // 引入引脚宏和 HAL 头文件

/* =========================================================
 * 当前状态
 * ========================================================= */
static int8_t s_dir = ARM_N20_DIR_STOP;  // 当前方向
static uint8_t s_in1_state = 0;          // 上一次 IN1 输出电平
static uint8_t s_in2_state = 0;          // 上一次 IN2 输出电平

/* =========================================================
 * 更新 H 桥两个输入引脚
 * IN1=1/IN2=0 正转，IN1=0/IN2=1 反转，两者都为 0 停止
 * 只在电平变化时写 GPIO
 * ========================================================= */
static void ArmStep_WritePins(uint8_t in1, uint8_t in2)
{
    if (in1 == s_in1_state && in2 == s_in2_state) { // 状态没变
        return;                          // 直接返回
    }
    s_in1_state = in1;                   // 保存 IN1 状态
    s_in2_state = in2;                   // 保存 IN2 状态

    HAL_GPIO_WritePin(N20_IN1_GPIO_Port, // 写 N20_IN1（PE7）
                      N20_IN1_Pin,
                      in1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(N20_IN2_GPIO_Port, // 写 N20_IN2（PE8）
                      N20_IN2_Pin,
                      in2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* =========================================================
 * 初始化
 * ========================================================= */
void ArmStep_Init(void)
{
    s_dir = ARM_N20_DIR_STOP;            // 方向清零
    s_in1_state = 0xFF;                  // 强制写一次低电平
    s_in2_state = 0xFF;                  // 强制写一次低电平
    ArmStep_WritePins(0, 0);             // IN1=0，IN2=0，电机停止
}

/* =========================================================
 * 设置方向（普通 GPIO 电平控制）
 * dir > 0：正转；dir < 0：反转；dir = 0：停止
 * ========================================================= */
void ArmStep_SetDir(int8_t dir)
{
    if (dir > 0) {                       // 正转
        s_dir = ARM_N20_DIR_FORWARD;     // 保存方向
        ArmStep_WritePins(1, 0);         // IN1 高，IN2 低
    } else if (dir < 0) {                // 反转
        s_dir = ARM_N20_DIR_REVERSE;     // 保存方向
        ArmStep_WritePins(0, 1);         // IN1 低，IN2 高
    } else {                             // 停止
        s_dir = ARM_N20_DIR_STOP;        // 保存方向
        ArmStep_WritePins(0, 0);         // 两路输入拉低
    }
}

/* =========================================================
 * 停止输出
 * ========================================================= */
void ArmStep_Stop(void)
{
    ArmStep_SetDir(ARM_N20_DIR_STOP);    // 两路输入拉低
}

/* =========================================================
 * 读取当前方向
 * ========================================================= */
int8_t ArmStep_GetDir(void)
{
    return s_dir;                        // 返回当前方向
}

