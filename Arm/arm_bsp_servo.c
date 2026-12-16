#include "arm_bsp_servo.h"               // 引入本模块头文件
#include "tim.h"                           // 引入 CubeMX 生成的定时器句柄

/* =========================================================
 * 单个 MG996R 舵机的硬件信息
 * ========================================================= */
typedef struct {
    TIM_HandleTypeDef *htim;             // 定时器句柄
    uint32_t channel;                    // 定时器通道
    int16_t min_deg;                     // 软件最小角度
    int16_t max_deg;                     // 软件最大角度
    int16_t home_deg;                    // 上电保持角度
    int16_t trim_us;                     // 脉宽微调
    uint8_t invert;                      // 1=反向安装
    int16_t angle;                       // 当前角度
    int16_t target;                      // 目标角度
    uint8_t step_deg;                    // 每 20ms 缓动角度
} ArmServoHw_t;

/* =========================================================
 * 四路舵机映射表（按 kelai.ioc 引脚分配）
 * 所有定时器均配置为 1MHz 计数、ARR=19999，即 50Hz，比较值就是 us
 *   TIM10/TIM11 在 APB2：168MHz / (167+1) = 1MHz
 *   TIM13/TIM14 在 APB1：84MHz  / (83+1)  = 1MHz
 * ========================================================= */
static ArmServoHw_t s_servo[ARM_SERVO_COUNT] = {
    { &htim10, TIM_CHANNEL_1,            // 云台水平旋转：PB8 / TIM10_CH1 / ARM_BASE
      ARM_SERVO_BASE_MIN_DEG, ARM_SERVO_BASE_MAX_DEG, ARM_SERVO_BASE_HOME_DEG,
      ARM_SERVO_BASE_TRIM_US, ARM_SERVO_BASE_INVERT,
      ARM_SERVO_BASE_HOME_DEG, ARM_SERVO_BASE_HOME_DEG, ARM_SERVO_STEP_DEG },
    { &htim11, TIM_CHANNEL_1,            // 大臂：PB9 / TIM11_CH1 / ARM_SHOULDER
      ARM_SERVO_SHOULDER_MIN_DEG, ARM_SERVO_SHOULDER_MAX_DEG, ARM_SERVO_SHOULDER_HOME_DEG,
      ARM_SERVO_SHOULDER_TRIM_US, ARM_SERVO_SHOULDER_INVERT,
      ARM_SERVO_SHOULDER_HOME_DEG, ARM_SERVO_SHOULDER_HOME_DEG, ARM_SERVO_STEP_DEG },
    { &htim13, TIM_CHANNEL_1,            // 小臂：PF8 / TIM13_CH1 / ARM_ELBOW
      ARM_SERVO_ELBOW_MIN_DEG, ARM_SERVO_ELBOW_MAX_DEG, ARM_SERVO_ELBOW_HOME_DEG,
      ARM_SERVO_ELBOW_TRIM_US, ARM_SERVO_ELBOW_INVERT,
      ARM_SERVO_ELBOW_HOME_DEG, ARM_SERVO_ELBOW_HOME_DEG, ARM_SERVO_STEP_DEG },
    { &htim14, TIM_CHANNEL_1,            // 臂上第三舵机：PF9 / TIM14_CH1 / GRIP_L
      ARM_SERVO_WRIST_MIN_DEG, ARM_SERVO_WRIST_MAX_DEG, ARM_SERVO_WRIST_HOME_DEG,
      ARM_SERVO_WRIST_TRIM_US, ARM_SERVO_WRIST_INVERT,
      ARM_SERVO_WRIST_HOME_DEG, ARM_SERVO_WRIST_HOME_DEG, ARM_SERVO_STEP_DEG },
};

/* =========================================================
 * 角度转脉宽（单位 us）
 * MG996R 线性映射：0°->500us，180°->2500us
 * ========================================================= */
static uint16_t ArmServo_AngleToUs(const ArmServoHw_t *s, int16_t angle)
{
    int32_t phys = s->invert ? (180 - angle) : angle; // 处理反向安装
    int32_t us = ARM_SERVO_PWM_MIN_US + // 基准 500us
                 (int32_t)(ARM_SERVO_PWM_MAX_US - ARM_SERVO_PWM_MIN_US) * phys / 180 + // 按角度线性展开
                 s->trim_us;             // 加入安装微调

    if (us < ARM_SERVO_PWM_MIN_US) {     // 低于脉搏下限
        us = ARM_SERVO_PWM_MIN_US;       // 钳位
    }
    if (us > ARM_SERVO_PWM_MAX_US) {     // 高于脉宽上限
        us = ARM_SERVO_PWM_MAX_US;       // 钳位
    }
    return (uint16_t)us;                 // 返回比较值
}

/* =========================================================
 * 初始化：先写比较值，再开 PWM
 * 这样上电第一帧就是 HOME 角度，舵机立即保持在初始角度
 * ========================================================= */
void ArmServo_Init(void)
{
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
        ArmServoHw_t *s = &s_servo[i];   // 取当前舵机
        s->angle = s->home_deg;          // 当前角度设为初始角
        s->target = s->home_deg;         // 目标角度设为初始角
        __HAL_TIM_SET_COMPARE(s->htim,   // 先输出初始角度脉宽
                              s->channel,
                              ArmServo_AngleToUs(s, s->angle));
        HAL_TIM_PWM_Start(s->htim, s->channel); // 启动 50Hz PWM
    }
}

/* =========================================================
 * 设置目标角度（内部软件限幅）
 * ========================================================= */
void ArmServo_SetAngle(uint8_t id, int16_t angle)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return;                          // 直接返回
    }

    ArmServoHw_t *s = &s_servo[id];      // 取当前舵机
    if (angle < s->min_deg) {            // 低于软件下限
        angle = s->min_deg;              // 钳位
    }
    if (angle > s->max_deg) {            // 高于软件上限
        angle = s->max_deg;              // 钳位
    }
    s->target = angle;                   // 只改目标，由 Task 缓动
}

/* =========================================================
 * 保持当前角度：目标改为当前角，立即停住缓动
 * ========================================================= */
void ArmServo_Hold(uint8_t id)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return;                          // 直接返回
    }
    s_servo[id].target = s_servo[id].angle; // 目标改为当前角
}

/* =========================================================
 * 缓动任务：每 20ms 调用一次
 * 内部解算角度后转换成对应 PWM 脉宽输出
 * ========================================================= */
void ArmServo_Task(void)
{
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
        ArmServoHw_t *s = &s_servo[i];   // 取当前舵机

        if (s->angle < s->target) {      // 需要向大角度转
            s->angle += (int16_t)s->step_deg; // 每次增加固定步长
            if (s->angle > s->target) {  // 不要越过目标
                s->angle = s->target;    // 直接对齐
            }
        } else if (s->angle > s->target) { // 需要向小角度转
            s->angle -= (int16_t)s->step_deg; // 每次减少固定步长
            if (s->angle < s->target) {  // 不要越过目标
                s->angle = s->target;    // 直接对齐
            }
        }

        __HAL_TIM_SET_COMPARE(s->htim,   // 更新比较值
                              s->channel,
                              ArmServo_AngleToUs(s, s->angle));
    }
}

/* =========================================================
 * 是否全部到位
 * ========================================================= */
uint8_t ArmServo_IsSettled(void)
{
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) { // 遍历四路
        if (s_servo[i].angle != s_servo[i].target) { // 有一路未到位
            return 0;                    // 返回未到位
        }
    }
    return 1;                            // 全部到位
}

/* =========================================================
 * 读取接口
 * ========================================================= */
int16_t ArmServo_GetAngle(uint8_t id)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return 0;                        // 返回 0
    }
    return s_servo[id].angle;            // 返回当前角度
}

int16_t ArmServo_GetTarget(uint8_t id)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return 0;                        // 返回 0
    }
    return s_servo[id].target;           // 返回目标角度
}

int16_t ArmServo_GetMin(uint8_t id)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return 0;                        // 返回 0
    }
    return s_servo[id].min_deg;          // 返回最小角度
}

int16_t ArmServo_GetMax(uint8_t id)
{
    if (id >= ARM_SERVO_COUNT) {         // 编号越界
        return 0;                        // 返回 0
    }
    return s_servo[id].max_deg;          // 返回最大角度
}
