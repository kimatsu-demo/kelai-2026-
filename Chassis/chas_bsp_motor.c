#include "chas_bsp_motor.h"                 // 引入本模块头文件，保证声明和定义一致
#include "chas_config.h"                    // 引入电机 PWM 上限、CPR、方向符号等参数
#include <stdlib.h>                         // 引入 abs()，用于取 PWM 绝对值

/* =========================================================
 * CubeMX 生成的定时器句柄
 * TIM1：M1/M2 的 IN1/IN2
 * TIM8：M3/M4 的 IN1/IN2
 * TIM2–TIM5：四路编码器
 * ========================================================= */
extern TIM_HandleTypeDef htim1;             // TIM1 句柄，4 路 PWM
extern TIM_HandleTypeDef htim8;             // TIM8 句柄，4 路 PWM
extern TIM_HandleTypeDef htim2;             // TIM2 句柄，左前编码器
extern TIM_HandleTypeDef htim3;             // TIM3 句柄，右前编码器
extern TIM_HandleTypeDef htim4;             // TIM4 句柄，左后编码器
extern TIM_HandleTypeDef htim5;             // TIM5 句柄，右后编码器

/* =========================================================
 * 单个 DRV8871 的硬件映射
 * ========================================================= */
typedef struct {                            // 描述一个电机的两路 PWM 和方向符号
    TIM_HandleTypeDef *in1_tim;             // IN1 所在定时器
    uint32_t in1_channel;                   // IN1 的定时器通道
    TIM_HandleTypeDef *in2_tim;             // IN2 所在定时器
    uint32_t in2_channel;                   // IN2 的定时器通道
    int8_t sign;                            // 电机方向：+1 或 -1
} ChasMotorHw_t;                            // 电机硬件映射结构体类型

/* =========================================================
 * 四个电机的映射
 * 这里必须和 CubeMX 的引脚分配一致：
 *   M1：TIM1_CH1/CH2，PE9/PE11
 *   M2：TIM1_CH3/CH4，PE13/PE14
 *   M3：TIM8_CH1/CH2，PC6/PC7
 *   M4：TIM8_CH3/CH4，PC8/PC9
 * ========================================================= */
static const ChasMotorHw_t s_motor[CHAS_MOTOR_COUNT] = { // 四个电机映射表
    { &htim1, TIM_CHANNEL_1, &htim1, TIM_CHANNEL_2, CHAS_MOTOR_SIGN_FL }, // 左前
    { &htim1, TIM_CHANNEL_3, &htim1, TIM_CHANNEL_4, CHAS_MOTOR_SIGN_FR }, // 右前
    { &htim8, TIM_CHANNEL_1, &htim8, TIM_CHANNEL_2, CHAS_MOTOR_SIGN_RL }, // 左后
    { &htim8, TIM_CHANNEL_3, &htim8, TIM_CHANNEL_4, CHAS_MOTOR_SIGN_RR }, // 右后
};

/* =========================================================
 * 编码器定时器和上次计数值
 * ========================================================= */
static TIM_HandleTypeDef *const s_enc_tim[CHAS_MOTOR_COUNT] = { // 编码器定时器表
    &htim2,                                 // 左前编码器
    &htim3,                                 // 右前编码器
    &htim4,                                 // 左后编码器
    &htim5,                                 // 右后编码器
};

static int32_t s_enc_last[CHAS_MOTOR_COUNT]; // 保存上一次编码器计数值

/* =========================================================
 * 初始化
 * ========================================================= */
void ChasMotor_Init(void)                   // 初始化电机和编码器
{
    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 遍历四个电机
        __HAL_TIM_SET_COMPARE(s_motor[i].in1_tim, // 设置 IN1 比较值
                              s_motor[i].in1_channel, // IN1 通道
                              0);                    // 初始占空比 0
        __HAL_TIM_SET_COMPARE(s_motor[i].in2_tim, // 设置 IN2 比较值
                              s_motor[i].in2_channel, // IN2 通道
                              0);                    // 初始占空比 0
    }

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // 启动 TIM1_CH1
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2); // 启动 TIM1_CH2
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); // 启动 TIM1_CH3
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // 启动 TIM1_CH4

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1); // 启动 TIM8_CH1
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2); // 启动 TIM8_CH2
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3); // 启动 TIM8_CH3
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4); // 启动 TIM8_CH4

    ChasEncoder_Init();                     // 启动四路编码器
}

/* =========================================================
 * 单个电机滑行：IN1=0，IN2=0
 * 这个函数只做一件事，避免 Set() 以后加副作用时污染 CoastAll
 * ========================================================= */
static void ChasMotor_CoastOne(uint8_t id)  // 单个电机滑行
{
    if (id >= CHAS_MOTOR_COUNT) {           // 编号越界
        return;                             // 直接返回
    }

    __HAL_TIM_SET_COMPARE(s_motor[id].in1_tim, // IN1 = 0
                          s_motor[id].in1_channel,
                          0);
    __HAL_TIM_SET_COMPARE(s_motor[id].in2_tim, // IN2 = 0
                          s_motor[id].in2_channel,
                          0);
}

/* =========================================================
 * 设置单个电机
 *
 * DRV8871 真值表：
 *   IN1=1, IN2=0：正转
 *   IN1=0, IN2=1：反转
 *   IN1=0, IN2=0：滑行
 *   IN1=1, IN2=1：刹车
 *
 * 本函数只做正转/反转/滑行，不做刹车；
 * 刹车由 ChasMotor_BrakeAll() 单独负责。
 * ========================================================= */
void ChasMotor_Set(uint8_t id, int16_t cmd) // 设置指定电机
{
    if (id >= CHAS_MOTOR_COUNT) {           // 电机编号越界
        return;                             // 直接返回，防止数组越界
    }

    if (cmd > 1000) {                       // 上限幅
        cmd = 1000;                         // 限制到 +1000
    } else if (cmd < -1000) {               // 下限幅
        cmd = -1000;                        // 限制到 -1000
    }

    int32_t signed_cmd = (int32_t)cmd * s_motor[id].sign; // 应用电机方向校准
    uint16_t duty = (uint16_t)((uint32_t)abs(signed_cmd) * CHAS_MOTOR_PWM_MAX / 1000U); // 换算成定时器比较值

    if (signed_cmd > 0) {                   // 正转
        __HAL_TIM_SET_COMPARE(s_motor[id].in1_tim, // IN1 输出 PWM
                              s_motor[id].in1_channel,
                              duty);        // 占空比 = duty
        __HAL_TIM_SET_COMPARE(s_motor[id].in2_tim, // IN2 保持低电平
                              s_motor[id].in2_channel,
                              0);           // IN2 = 0
    } else if (signed_cmd < 0) {            // 反转
        __HAL_TIM_SET_COMPARE(s_motor[id].in1_tim, // IN1 保持低电平
                              s_motor[id].in1_channel,
                              0);           // IN1 = 0
        __HAL_TIM_SET_COMPARE(s_motor[id].in2_tim, // IN2 输出 PWM
                              s_motor[id].in2_channel,
                              duty);        // 占空比 = duty
    } else {                                // cmd = 0
        ChasMotor_CoastOne(id);             // 复用单电机滑行
    }
}

/* =========================================================
 * 四轮滑行停止：IN1=0，IN2=0
 * ========================================================= */
void ChasMotor_StopAll(void)                // 停止全部电机
{
    ChasMotor_CoastAll();                   // 调用滑行停止
}

/* =========================================================
 * 四轮滑行：IN1=0，IN2=0
 * ========================================================= */
void ChasMotor_CoastAll(void)               // 四轮滑行
{
    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 遍历四个电机
        ChasMotor_CoastOne(i);              // 复用单电机滑行
    }
}

/* =========================================================
 * 四轮刹车：IN1=1，IN2=1
 * 注意：刹车会让电机两端短接，电流大，不要长时间保持
 * ========================================================= */
void ChasMotor_BrakeAll(void)               // 四轮刹车
{
    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 遍历四个电机
        __HAL_TIM_SET_COMPARE(s_motor[i].in1_tim, // IN1 = 100%
                              s_motor[i].in1_channel,
                              CHAS_MOTOR_PWM_MAX);
        __HAL_TIM_SET_COMPARE(s_motor[i].in2_tim, // IN2 = 100%
                              s_motor[i].in2_channel,
                              CHAS_MOTOR_PWM_MAX);
    }
}

/* =========================================================
 * 编码器初始化
 * ========================================================= */
void ChasEncoder_Init(void)                 // 初始化四路编码器
{
    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 遍历四个编码器
        HAL_TIM_Encoder_Start(s_enc_tim[i], TIM_CHANNEL_ALL); // 启动编码器模式
        __HAL_TIM_SET_COUNTER(s_enc_tim[i], 0); // 计数器清零
        s_enc_last[i] = 0;                  // 上次计数值清零
    }
}

/* =========================================================
 * 读取编码器增量
 * 读取后把上次值更新为当前值，下次调用返回新的增量
 * ========================================================= */
int32_t ChasEncoder_GetDelta(uint8_t id)    // 读取指定编码器增量
{
    if (id >= CHAS_MOTOR_COUNT) {           // 编号越界
        return 0;                           // 返回 0
    }

    uint32_t now = __HAL_TIM_GET_COUNTER(s_enc_tim[id]); // 读取当前计数
    int32_t delta = (int32_t)(now - (uint32_t)s_enc_last[id]); // 计算增量，自动处理溢出
    s_enc_last[id] = (int32_t)now;          // 更新上次计数

    if (id == CHAS_MOTOR_FL) {              // 左前编码器
        return delta * CHAS_ENCODER_SIGN_FL; // 应用方向符号
    } else if (id == CHAS_MOTOR_FR) {       // 右前编码器
        return delta * CHAS_ENCODER_SIGN_FR; // 应用方向符号
    } else if (id == CHAS_MOTOR_RL) {       // 左后编码器
        return delta * CHAS_ENCODER_SIGN_RL; // 应用方向符号
    } else {                                // 右后编码器
        return delta * CHAS_ENCODER_SIGN_RR; // 应用方向符号
    }
}

/* =========================================================
 * 编码器增量转 RPM
 * RPM = 增量 / 输出轴每转计数 / dt × 60
 * ========================================================= */
float ChasEncoder_GetRPM(uint8_t id, float dt_s) // 读取指定编码器 RPM
{
    if (dt_s <= 0.0f) {                     // 采样周期必须大于 0
        return 0.0f;                        // 非法周期返回 0
    }

    int32_t delta = ChasEncoder_GetDelta(id); // 读取本次增量
    return ((float)delta / CHAS_ENCODER_CPR_OUT / dt_s) * 60.0f; // 转成 RPM
}

/* =========================================================
 * 编码器增量转线速度
 * m/s = RPM / 60 × π × 轮径
 * ========================================================= */
float ChasEncoder_GetMps(uint8_t id, float dt_s) // 读取指定编码器线速度
{
    float rpm = ChasEncoder_GetRPM(id, dt_s); // 先算 RPM
    return (rpm / 60.0f) * (3.1415926f * CHAS_WHEEL_DIAMETER_M); // 再转 m/s
}

/* =========================================================
 * 四路编码器计数清零
 * ========================================================= */
void ChasEncoder_ResetAll(void)             // 清零四路编码器
{
    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 遍历四个编码器
        __HAL_TIM_SET_COUNTER(s_enc_tim[i], 0); // 计数器清零
        s_enc_last[i] = 0;                  // 上次值清零
    }
}
