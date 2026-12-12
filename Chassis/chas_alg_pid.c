#include "chas_alg_pid.h"                  // 引入 PID 头文件，保证声明和定义一致
#include <stddef.h>                        // 引入 NULL，用于空指针保护

/* =========================================================
 * PID 初始化
 * 数据流：
 *   target, actual -> error -> P/I/D -> out
 * 初始化只设置参数，不产生输出
 * ========================================================= */
void ChasPID_Init(ChasPID_t *pid,           // 待初始化的 PID 对象
                  float kp,                 // 比例系数
                  float ki,                 // 积分系数
                  float kd,                 // 微分系数
                  float out_max)            // 输出限幅
{
    if (pid == NULL) {                      // 空指针保护
        return;                             // 直接返回，避免 HardFault
    }

    pid->kp = kp;                           // 保存比例系数
    pid->ki = ki;                           // 保存积分系数
    pid->kd = kd;                           // 保存微分系数

    pid->integral = 0.0f;                   // 积分从 0 开始
    pid->prev_actual = 0.0f;                // 上一次实际值先清 0
    pid->out = 0.0f;                        // 输出先清 0

    if (out_max < 0.0f) {                   // 输出上限不能是负数
        out_max = -out_max;                 // 如果是负数，取绝对值
    }
    pid->out_max = out_max;                 // 保存输出限幅

    if (ki > 0.001f) {                      // 如果积分系数足够大
        pid->integral_max = out_max / ki;   // 积分限幅 = 输出上限 / Ki
    } else {                                // 如果 Ki 很小或为 0
        pid->integral_max = out_max;        // 积分限幅直接等于输出上限
    }
}

/* =========================================================
 * PID 复位
 * 传入当前实际值，避免第一次 Update 时微分项突变
 * ========================================================= */
void ChasPID_Reset(ChasPID_t *pid,          // 待复位的 PID 对象
                   float actual)            // 当前实际测量值
{
    if (pid == NULL) {                      // 空指针保护
        return;                             // 直接返回
    }

    pid->integral = 0.0f;                   // 清空积分
    pid->prev_actual = actual;              // 用当前值作为微分起点
    pid->out = 0.0f;                        // 清空输出
}

/* =========================================================
 * 在线修改增益
 * 不清积分，适合 VOFA/上位机调参
 * ========================================================= */
void ChasPID_SetGains(ChasPID_t *pid,       // PID 对象
                      float kp,             // 新比例系数
                      float ki,             // 新积分系数
                      float kd)             // 新微分系数
{
    if (pid == NULL) {                      // 空指针保护
        return;                             // 直接返回
    }

    pid->kp = kp;                           // 更新 Kp
    pid->ki = ki;                           // 更新 Ki
    pid->kd = kd;                           // 更新 Kd

    if (ki > 0.001f) {                      // 根据新 Ki 重算积分限幅
        pid->integral_max = pid->out_max / ki; // 防止积分饱和
    } else {                                // Ki 很小或为 0
        pid->integral_max = pid->out_max;   // 积分限幅等于输出限幅
    }
}

/* =========================================================
 * 执行一次 PID
 *
 * 采用“微分先行”：
 *   P 用当前误差
 *   I 用误差累计
 *   D 用实际值的变化量，而不是误差变化量
 * 这样目标值突变时不会产生微分冲击
 * ========================================================= */
float ChasPID_Update(ChasPID_t *pid,        // PID 对象
                     float target,          // 目标值
                     float actual,          // 实际值
                     float dt)              // 采样周期，s
{
    if (pid == NULL) {                      // 空指针保护
        return 0.0f;                        // 没有对象就返回 0
    }

    if (dt <= 0.0f) {                       // 采样周期必须大于 0
        return pid->out;                    // 非法周期直接返回上次输出
    }

    float error = target - actual;           // 当前误差 = 目标 - 实际

    pid->integral += error * dt;             // 积分累计：误差 × 时间

    if (pid->integral > pid->integral_max) { // 积分超过正上限
        pid->integral = pid->integral_max;   // 钳位，防止积分饱和
    } else if (pid->integral < -pid->integral_max) { // 积分低于负下限
        pid->integral = -pid->integral_max;  // 钳位到负下限
    }

    float d_actual = (actual - pid->prev_actual) / dt; // 实际值变化率
    pid->prev_actual = actual;               // 保存本次实际值，供下次使用

    float out = (pid->kp * error) +          // 比例项
                (pid->ki * pid->integral) -  // 积分项
                (pid->kd * d_actual);        // 微分项：微分先行，所以是减

    if (out > pid->out_max) {                // 输出超过正上限
        out = pid->out_max;                  // 钳位到正上限
    } else if (out < -pid->out_max) {        // 输出低于负下限
        out = -pid->out_max;                 // 钳位到负下限
    }

    pid->out = out;                          // 保存本次输出
    return out;                              // 返回控制量给电机
}

/* =========================================================
 * 读取上一次输出
 * ========================================================= */
float ChasPID_GetOutput(const ChasPID_t *pid) // 传入 PID 对象
{
    if (pid == NULL) {                       // 空指针保护
        return 0.0f;                         // 返回 0
    }

    return pid->out;                         // 返回上一次计算出的输出
}
