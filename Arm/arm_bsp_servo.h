#ifndef ARM_BSP_SERVO_H                  // 防止 arm_bsp_servo.h 被重复包含
#define ARM_BSP_SERVO_H                  // 定义包含守卫宏

#include <stdint.h>                      // 引入 uint8_t、int16_t 等类型

/* =========================================================
 * MG996R 参数
 * 50Hz PWM 信号：0° 对应 500us，180° 对应 2500us
 * 不同批次舵机可能有偏差，可逐路用 TRIM_US 微调
 * ========================================================= */
#define ARM_SERVO_PWM_MIN_US      500    // 0° 脉宽下限，单位 us
#define ARM_SERVO_PWM_MAX_US      2500   // 180° 脉宽上限，单位 us

/* =========================================================
 * 四路舵机机械参数
 * HOME：上电后舵机立即保持的角度
 * MIN/MAX：软件限位，防止撞机械结构
 * INVERT：0=正常方向，1=反向安装（内部按 180-角度 输出）
 * TRIM_US：脉宽微调，单位 us
 * ========================================================= */
#define ARM_SERVO_BASE_HOME_DEG       90 // 云台水平旋转上电角度
#define ARM_SERVO_BASE_MIN_DEG        0  // 云台水平最小角度
#define ARM_SERVO_BASE_MAX_DEG        180// 云台水平最大角度
#define ARM_SERVO_BASE_INVERT         0  // 云台是否反向安装
#define ARM_SERVO_BASE_TRIM_US        0  // 云台脉宽微调

#define ARM_SERVO_SHOULDER_HOME_DEG   90 // 大臂上电角度
#define ARM_SERVO_SHOULDER_MIN_DEG    20 // 大臂最小角度
#define ARM_SERVO_SHOULDER_MAX_DEG    160// 大臂最大角度
#define ARM_SERVO_SHOULDER_INVERT     0  // 大臂是否反向安装
#define ARM_SERVO_SHOULDER_TRIM_US    0  // 大臂脉宽微调

#define ARM_SERVO_ELBOW_HOME_DEG      90 // 小臂上电角度
#define ARM_SERVO_ELBOW_MIN_DEG       10 // 小臂最小角度
#define ARM_SERVO_ELBOW_MAX_DEG       170// 小臂最大角度
#define ARM_SERVO_ELBOW_INVERT        0  // 小臂是否反向安装
#define ARM_SERVO_ELBOW_TRIM_US       0  // 小臂脉宽微调

#define ARM_SERVO_WRIST_HOME_DEG      90 // 臂上第三舵机上电角度
#define ARM_SERVO_WRIST_MIN_DEG       0  // 臂上第三舵机最小角度
#define ARM_SERVO_WRIST_MAX_DEG       180// 臂上第三舵机最大角度
#define ARM_SERVO_WRIST_INVERT        0  // 臂上第三舵机是否反向安装
#define ARM_SERVO_WRIST_TRIM_US       0  // 臂上第三舵机脉宽微调

#define ARM_SERVO_STEP_DEG            4  // 每 20ms 最多转动角度，约 200°/s

/* =========================================================
 * 四路舵机编号（严格对应 kelai.ioc 引脚分配）
 * BASE     -> PB8  / TIM10_CH1（ARM_BASE，APB2 168MHz/(167+1)=1MHz）
 * SHOULDER -> PB9  / TIM11_CH1（ARM_SHOULDER，APB2 168MHz/(167+1)=1MHz）
 * ELBOW    -> PF8  / TIM13_CH1（ARM_ELBOW，APB1 84MHz/(83+1)=1MHz）
 * WRIST    -> PF9  / TIM14_CH1（GRIP_L，APB1 84MHz/(83+1)=1MHz）
 * 四路 ARR 均为 19999 -> 50Hz，比较值单位为 1us
 * ========================================================= */
typedef enum {
    ARM_SERVO_BASE = 0,                  // 下标 0：云台水平旋转
    ARM_SERVO_SHOULDER,                  // 下标 1：大臂
    ARM_SERVO_ELBOW,                     // 下标 2：小臂
    ARM_SERVO_WRIST,                     // 下标 3：臂上第三舵机
    ARM_SERVO_COUNT                      // 舵机总数，值为 4
} ArmServoId_t;

void ArmServo_Init(void);                // 初始化四路 PWM，并立即输出初始保持角
void ArmServo_SetAngle(uint8_t id, int16_t angle); // 设置目标角度（内部限幅）
void ArmServo_Hold(uint8_t id);          // 目标角改为当前角，立即保持当前位置
void ArmServo_Task(void);                // 每 20ms 调用，执行角度缓动
uint8_t ArmServo_IsSettled(void);        // 四路是否全部到位
int16_t ArmServo_GetAngle(uint8_t id);   // 读取当前角度
int16_t ArmServo_GetTarget(uint8_t id);  // 读取目标角度
int16_t ArmServo_GetMin(uint8_t id);     // 读取最小角度限制
int16_t ArmServo_GetMax(uint8_t id);     // 读取最大角度限制

#endif                                   // 结束 ARM_BSP_SERVO_H 的包含守卫
