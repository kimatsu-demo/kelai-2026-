#ifndef CHAS_ALG_KINEMATICS_H              // 防止本头文件被重复包含
#define CHAS_ALG_KINEMATICS_H              // 定义包含守卫宏，和上面的 #ifndef 配对

#include <stdint.h>                        // 引入 uint8_t 等固定宽度类型

/* =========================================================
 * 麦轮编号
 * 顺序必须和 chas_bsp_motor.c、PID 数组、编码器数组完全一致
 * ========================================================= */
typedef enum {                             // 枚举四个轮子的下标
    CHAS_WHEEL_FL = 0,                     // 下标 0：左前轮
    CHAS_WHEEL_FR,                         // 下标 1：右前轮
    CHAS_WHEEL_RL,                         // 下标 2：左后轮
    CHAS_WHEEL_RR,                         // 下标 3：右后轮
    CHAS_WHEEL_COUNT                       // 轮子总数，值为 4
} ChasWheelId_t;                           // 枚举类型名

/* =========================================================
 * 运动学初始化
 * 输入的是机械几何，不是编码器值
 * ========================================================= */
void ChasKinematics_Init(float wheel_diameter_m, // 轮子直径，单位 m
                         float track_m,          // 左右轮中心距，单位 m
                         float wheelbase_m);     // 前后轮中心距，单位 m

/* =========================================================
 * 输入底盘速度，输出四个轮子的线速度
 * vx：前进为正，单位 m/s
 * vy：向左为正，单位 m/s
 * wz：逆时针为正，单位 rad/s
 * out_mps[4]：按 FL/FR/RL/RR 顺序输出，单位 m/s
 * ========================================================= */
void ChasKinematics_CalcWheelMps(float vx,       // 底盘前后速度，m/s
                                 float vy,       // 底盘左右速度，m/s
                                 float wz,       // 底盘自转角速度，rad/s
                                 float out_mps[CHAS_WHEEL_COUNT]); // 输出四轮线速度

/* =========================================================
 * 输入底盘速度，直接输出四个轮子的目标 RPM
 * 内部先算 m/s，再按轮径换算成 RPM
 * ========================================================= */
void ChasKinematics_CalcWheelRpm(float vx,       // 底盘前后速度，m/s
                                 float vy,       // 底盘左右速度，m/s
                                 float wz,       // 底盘自转角速度，rad/s
                                 float out_rpm[CHAS_WHEEL_COUNT]); // 输出四轮目标 RPM

/* =========================================================
 * 单个轮子的线速度 <-> RPM 换算
 * 这两个函数给测试和 VOFA 调试用
 * ========================================================= */
float ChasKinematics_MpsToRpm(float mps);        // 输入线速度 m/s，返回 RPM
float ChasKinematics_RpmToMps(float rpm);        // 输入 RPM，返回线速度 m/s

/* =========================================================
 * 四轮 RPM 限幅
 * 原地自转时外侧轮速度可能超过最大速度，需要统一限幅
 * ========================================================= */
void ChasKinematics_ClampWheelRpm(float rpm[CHAS_WHEEL_COUNT], // 待限幅的四轮 RPM
                                  float max_rpm);                // 允许的最大绝对 RPM

/* =========================================================
 * 读取当前几何参数，调试时打印用
 * ========================================================= */
float ChasKinematics_GetWheelDiameter(void);     // 返回当前轮径，m
float ChasKinematics_GetTrack(void);              // 返回当前左右轮距，m
float ChasKinematics_GetWheelbase(void);          // 返回当前前后轮距，m

#endif                                             // 结束 CHAS_ALG_KINEMATICS_H
