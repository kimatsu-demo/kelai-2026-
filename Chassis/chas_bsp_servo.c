#include "chas_bsp_servo.h"                 // 引入本模块头文件
#include "chas_config.h"                    // 引入角度、周期等参数

extern TIM_HandleTypeDef htim9;             // TIM9：左前/右前轮腿
extern TIM_HandleTypeDef htim12;            // TIM12：左后/右后轮腿

/* =========================================================
 * 单个轮腿舵机的硬件信息
 * ========================================================= */
typedef struct {                            // 描述一个舵机
    TIM_HandleTypeDef *htim;                // 定时器句柄
    uint32_t channel;                       // 定时器通道
    int16_t min_us;                         // 0° 对应脉宽
    int16_t max_us;                         // 180° 对应脉宽
    int16_t angle;                          // 当前角度
    int16_t target;                         // 目标角度
    uint8_t speed;                          // 每 20ms 转动多少度
} ChasServoHw_t;                            // 舵机硬件结构体类型

/* =========================================================
 * 四个轮腿舵机映射
 * FL/FR 在 TIM9，RL/RR 在 TIM12
 * ========================================================= */
static ChasServoHw_t s_servo[CHAS_SERVO_COUNT] = { // 四路舵机表
    { &htim9,  TIM_CHANNEL_1, 500, 2500, 90, 90, 5 }, // 左前
    { &htim9,  TIM_CHANNEL_2, 500, 2500, 90, 90, 5 }, // 右前
    { &htim12, TIM_CHANNEL_1, 500, 2500, 90, 90, 5 }, // 左后
    { &htim12, TIM_CHANNEL_2, 500, 2500, 90, 90, 5 }, // 右后
};

/* =========================================================
 * 角度转脉宽
 * ========================================================= */
static uint16_t ChasServo_AngleToUs(const ChasServoHw_t *s, int16_t angle) // 角度转微秒
{
    int32_t us = s->min_us + (int32_t)(s->max_us - s->min_us) * angle / 180; // 线性映射
    if (us < s->min_us) {                   // 小于下限
        us = s->min_us;                     // 钳位
    }
    if (us > s->max_us) {                   // 大于上限
        us = s->max_us;                     // 钳位
    }
    return (uint16_t)us;                    // 返回脉宽
}

/* =========================================================
 * 初始化
 * ========================================================= */
void ChasServo_Init(void)                   // 初始化四路舵机
{
    for (uint8_t i = 0; i < CHAS_SERVO_COUNT; i++) { // 遍历四路
        __HAL_TIM_SET_COMPARE(s_servo[i].htim, // 先输出 1500us
                              s_servo[i].channel,
                              1500);
        HAL_TIM_PWM_Start(s_servo[i].htim, s_servo[i].channel); // 启动 PWM
    }
}

/* =========================================================
 * 设置目标角度
 * ========================================================= */
void ChasServo_SetAngle(uint8_t id, int16_t angle) // 设置角度
{
    if (id >= CHAS_SERVO_COUNT) {           // 编号越界
        return;                             // 直接返回
    }
    if (angle < 0) {                        // 小于 0°
        angle = 0;                          // 钳位到 0°
    }
    if (angle > 180) {                      // 大于 180°
        angle = 180;                        // 钳位到 180°
    }
    s_servo[id].target = angle;             // 只改目标，由 Task 缓动
}

/* =========================================================
 * 保持当前角度
 * ========================================================= */
void ChasServo_Hold(uint8_t id)             // 立即停住
{
    if (id >= CHAS_SERVO_COUNT) {           // 编号越界
        return;                             // 直接返回
    }
    s_servo[id].target = s_servo[id].angle; // 目标改成当前角
}

/* =========================================================
 * 缓动任务
 * ========================================================= */
void ChasServo_Task(void)                   // 每 20ms 调用
{
    for (uint8_t i = 0; i < CHAS_SERVO_COUNT; i++) { // 遍历四路
        ChasServoHw_t *s = &s_servo[i];     // 取当前舵机

        if (s->angle < s->target) {         // 需要正转
            s->angle += s->speed;           // 增加角度
            if (s->angle > s->target) {     // 不要超过目标
                s->angle = s->target;
            }
        } else if (s->angle > s->target) {  // 需要反转
            s->angle -= s->speed;           // 减少角度
            if (s->angle < s->target) {     // 不要低于目标
                s->angle = s->target;
            }
        }

        uint16_t us = ChasServo_AngleToUs(s, s->angle); // 角度转脉宽
        __HAL_TIM_SET_COMPARE(s->htim, s->channel, us); // 输出 PWM
    }
}

/* =========================================================
 * 是否全部到位
 * ========================================================= */
uint8_t ChasServo_IsSettled(void)           // 查询是否到位
{
    for (uint8_t i = 0; i < CHAS_SERVO_COUNT; i++) { // 遍历四路
        if (s_servo[i].angle != s_servo[i].target) { // 有一路没到
            return 0;                       // 返回未到位
        }
    }
    return 1;                               // 全部到位
}

/* =========================================================
 * 读取当前角度
 * ========================================================= */
int16_t ChasServo_GetAngle(uint8_t id)      // 读取角度
{
    if (id >= CHAS_SERVO_COUNT) {           // 编号越界
        return 0;                           // 返回 0
    }
    return s_servo[id].angle;               // 返回当前角度
}
