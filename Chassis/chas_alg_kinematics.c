#include "chas_alg_kinematics.h"           // 引入本模块头文件，保证声明和定义一致
#include <stddef.h>                        // 引入 NULL，用于空指针保护

/* =========================================================
 * 模块内部保存的机械几何
 * 这些值由 ChasKinematics_Init() 写入，后续计算只读
 * ========================================================= */
static float s_wheel_diameter_m = 0.0f;    // 轮子直径，单位 m
static float s_track_m = 0.0f;             // 左右轮中心距，单位 m
static float s_wheelbase_m = 0.0f;         // 前后轮中心距，单位 m

/* =========================================================
 * 圆周率常量
 * 不引用 math.h，避免为了一个 PI 增加库依赖
 * ========================================================= */
#define CHAS_PI 3.1415926f                 // 单精度圆周率

/* =========================================================
 * 初始化几何参数
 * 只有三个参数都大于 0 才认为初始化成功
 * ========================================================= */
void ChasKinematics_Init(float wheel_diameter_m, // 轮子直径，m
                         float track_m,          // 左右轮中心距，m
                         float wheelbase_m)      // 前后轮中心距，m
{
    if (wheel_diameter_m > 0.0f) {          // 轮径必须为正数
        s_wheel_diameter_m = wheel_diameter_m; // 保存轮径
    } else {                                // 轮径非法
        s_wheel_diameter_m = 0.0f;          // 置 0，后续计算会直接输出 0
    }

    if (track_m > 0.0f) {                   // 左右轮距必须为正数
        s_track_m = track_m;                // 保存左右轮距
    } else {                                // 左右轮距非法
        s_track_m = 0.0f;                   // 置 0
    }

    if (wheelbase_m > 0.0f) {               // 前后轮距必须为正数
        s_wheelbase_m = wheelbase_m;        // 保存前后轮距
    } else {                                // 前后轮距非法
        s_wheelbase_m = 0.0f;               // 置 0
    }
}

/* =========================================================
 * 麦轮逆运动学
 *
 * 数据流：
 *   vx, vy, wz
 *      -> 麦轮几何公式
 *      -> out_mps[FL/FR/RL/RR]
 *
 * 坐标约定：
 *   vx > 0：向前
 *   vy > 0：向左
 *   wz > 0：逆时针
 *
 * 如果实车横移方向相反，优先检查 vy 的符号；
 * 如果自转方向相反，优先检查 wz 的符号。
 * ========================================================= */
void ChasKinematics_CalcWheelMps(float vx,       // 前后速度，m/s
                                 float vy,       // 左右速度，m/s
                                 float wz,       // 自转角速度，rad/s
                                 float out_mps[CHAS_WHEEL_COUNT]) // 输出四轮线速度
{
    if (out_mps == NULL) {                   // 输出数组不能是空指针
        return;                              // 空指针直接返回，避免 HardFault
    }

    if ((s_wheel_diameter_m <= 0.0f) ||      // 轮径无效
        (s_track_m <= 0.0f) ||               // 左右轮距无效
        (s_wheelbase_m <= 0.0f)) {           // 前后轮距无效
        for (uint8_t i = 0; i < CHAS_WHEEL_COUNT; i++) { // 遍历四个轮子
            out_mps[i] = 0.0f;               // 几何无效时输出 0，禁止动车
        }
        return;                              // 结束函数
    }

    /* 麦轮几何常数：k = (前后轮距 + 左右轮距) / 2 */
    const float k = (s_wheelbase_m + s_track_m) * 0.5f; // 单位 m

    /* X 型麦轮标准公式，输出为每个轮子的线速度，单位 m/s */
    out_mps[CHAS_WHEEL_FL] = vx - vy - k * wz; // 左前轮
    out_mps[CHAS_WHEEL_FR] = vx + vy + k * wz; // 右前轮
    out_mps[CHAS_WHEEL_RL] = vx + vy - k * wz; // 左后轮
    out_mps[CHAS_WHEEL_RR] = vx - vy + k * wz; // 右后轮
}

/* =========================================================
 * 麦轮逆运动学 + 线速度转 RPM
 * 先调用 CalcWheelMps 得到 m/s，再逐个换算成 RPM
 * ========================================================= */
void ChasKinematics_CalcWheelRpm(float vx,       // 前后速度，m/s
                                 float vy,       // 左右速度，m/s
                                 float wz,       // 自转角速度，rad/s
                                 float out_rpm[CHAS_WHEEL_COUNT]) // 输出四轮目标 RPM
{
    if (out_rpm == NULL) {                   // 输出数组不能是空指针
        return;                              // 空指针直接返回
    }

    float wheel_mps[CHAS_WHEEL_COUNT];       // 临时保存四轮线速度

    ChasKinematics_CalcWheelMps(vx, vy, wz, wheel_mps); // 先算四轮线速度

    for (uint8_t i = 0; i < CHAS_WHEEL_COUNT; i++) { // 遍历四个轮子
        out_rpm[i] = ChasKinematics_MpsToRpm(wheel_mps[i]); // m/s 转 RPM
    }
}

/* =========================================================
 * 线速度转 RPM
 * rpm = (mps / (PI * D)) * 60
 * ========================================================= */
float ChasKinematics_MpsToRpm(float mps)        // 输入线速度，m/s
{
    if (s_wheel_diameter_m <= 0.0f) {        // 轮径无效
        return 0.0f;                         // 返回 0，避免除零
    }

    const float circumference_m = CHAS_PI * s_wheel_diameter_m; // 轮子周长，m
    return (mps / circumference_m) * 60.0f;  // 转/秒 × 60 = RPM
}

/* =========================================================
 * RPM 转线速度
 * mps = (rpm / 60) * PI * D
 * ========================================================= */
float ChasKinematics_RpmToMps(float rpm)        // 输入 RPM
{
    if (s_wheel_diameter_m <= 0.0f) {        // 轮径无效
        return 0.0f;                         // 返回 0
    }

    const float circumference_m = CHAS_PI * s_wheel_diameter_m; // 轮子周长，m
    return (rpm / 60.0f) * circumference_m;  // RPM 转 m/s
}

/* =========================================================
 * 四轮 RPM 限幅
 * 原地自转时外侧轮可能超过电机最大 RPM，必须统一限幅
 * ========================================================= */
void ChasKinematics_ClampWheelRpm(float rpm[CHAS_WHEEL_COUNT], // 待限幅的四轮 RPM
                                  float max_rpm)                // 允许的最大绝对 RPM
{
    if (rpm == NULL) {                       // 数组不能是空指针
        return;                              // 空指针直接返回
    }

    if (max_rpm < 0.0f) {                    // 最大值不能是负数
        max_rpm = -max_rpm;                  // 负数取绝对值
    }

    for (uint8_t i = 0; i < CHAS_WHEEL_COUNT; i++) { // 遍历四个轮子
        if (rpm[i] > max_rpm) {              // 超过正上限
            rpm[i] = max_rpm;                // 钳位到正上限
        } else if (rpm[i] < -max_rpm) {      // 超过负下限
            rpm[i] = -max_rpm;               // 钳位到负下限
        }
    }
}

/* =========================================================
 * 读取当前几何参数
 * 调试时可以直接用 VOFA 打印，确认是不是量错了
 * ========================================================= */
float ChasKinematics_GetWheelDiameter(void)      // 返回轮径，m
{
    return s_wheel_diameter_m;                   // 返回内部保存的轮径
}

float ChasKinematics_GetTrack(void)              // 返回左右轮距，m
{
    return s_track_m;                            // 返回内部保存的左右轮距
}

float ChasKinematics_GetWheelbase(void)          // 返回前后轮距，m
{
    return s_wheelbase_m;                        // 返回内部保存的前后轮距
}
