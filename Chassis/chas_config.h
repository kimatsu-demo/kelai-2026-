#ifndef CHAS_CONFIG_H                    // 防止 chas_config.h 被重复包含
#define CHAS_CONFIG_H                    // 定义包含守卫宏

#include "common_config.h"               // 引入遥控、急停、键码等公共定义

/* =========================================================
 * 底盘模式
 * ========================================================= */
typedef enum {                           // 底盘运行模式
    CHASSIS_MODE_FLAT = 0,               // 平地模式：麦轮 + PID
    CHASSIS_MODE_STEP                    // 台阶模式：固定 PWM
} ChassisMode_t;                         // 模式类型名

/* =========================================================
 * 1. 底盘机械几何
 * 这些值决定麦轮解算和速度换算，必须和实车一致
 * ========================================================= */
#define CHAS_WHEEL_DIAMETER_M       0.097f
                                         // 麦轮直径，单位 m；97mm 轮对应 0.097
#define CHAS_GEAR_RATIO             90.0f
                                         // MG520 减速比 90:1；编码器在电机轴，输出轴要乘这个
#define CHAS_ENCODER_CPR_MOTOR      44.0f
                                         // 电机轴编码器每转计数：11 PPR × 4 倍频 = 44
                                         //尾部磁环1圈11个脉冲
#define CHAS_ENCODER_CPR_OUT        (CHAS_ENCODER_CPR_MOTOR * CHAS_GEAR_RATIO)
                                         // 输出轴每转计数：44 × 90 = 3960
#define CHAS_TRACK_M                0.295f
                                         // 左右轮中心距，单位 m；必须先量车再改，不要照抄//290
#define CHAS_WHEELBASE_M            0.253f
                                         // 前后轮中心距，单位 m；必须先量车再改//245
#define CHAS_WHEEL_CIRCUMFERENCE_M  (3.1415926f * CHAS_WHEEL_DIAMETER_M)
                                         // 轮子周长，单位 m；线速度换算 RPM 时用

/* =========================================================
 * 2. 电机方向校准
 * +1 = 正转，-1 = 反转
 * 调试方法：给正 PWM，轮子应让车向前；反了就把对应值改成 -1
 * ========================================================= */
#define CHAS_MOTOR_SIGN_FL          (+1) // 左前电机方向
#define CHAS_MOTOR_SIGN_FR          (+1) // 右前电机方向
#define CHAS_MOTOR_SIGN_RL          (+1) // 左后电机方向
#define CHAS_MOTOR_SIGN_RR          (+1) // 右后电机方向

/* =========================================================
 * 3. 编码器方向校准
 * +1 = 手转轮子前进时 RPM 为正，-1 = 相反
 * 调试方法：手转轮子向前，看串口打印 RPM 符号
 * ========================================================= */
#define CHAS_ENCODER_SIGN_FL        (+1) // 左前编码器方向
#define CHAS_ENCODER_SIGN_FR        (+1) // 右前编码器方向
#define CHAS_ENCODER_SIGN_RL        (+1) // 左后编码器方向
#define CHAS_ENCODER_SIGN_RR        (+1) // 右后编码器方向

/* =========================================================
 * 4. 平地模式速度/PID
 * ========================================================= */
#define CHAS_MAX_LINEAR_MPS         0.35f
                                         // 平地最大前进/后退速度，单位 m/s；先 0.2 起步
#define CHAS_MAX_ANGULAR_RADPS      1.50f
                                         // 平地最大自转角速度，单位 rad/s；给横移/自转预留
#define CHAS_PID_KP                 1.8f  // 速度环比例系数，先给 1.8，装车后再调
#define CHAS_PID_KI                 0.6f  // 速度环积分系数，消除稳态误差
#define CHAS_PID_KD                 0.0f  // 速度环微分系数，一般先给 0
#define CHAS_PID_OUT_MAX            1000.0f
                                         // PID 输出限幅，对应 Motor_Set 的 -1000..1000
/* ===================== 控制方式 ===================== */
#define CHAS_USE_PID                0
// 0 = 开环遥控（不依赖编码器，先保证能跑）
// 1 = 速度环 PID（四个编码器都接好后再打开）

#define CHAS_OPENLOOP_PWM_MAX       800.0f
// 开环最大 PWM；太大容易冲，太小爬不动，现场只调这个数


#define CHAS_CONTROL_PERIOD_MS      10    // 底盘控制周期，10ms 一次 PID
#define CHAS_CONTROL_DT_S           0.01f
                                         // PID 的 dt，必须和 CHAS_CONTROL_PERIOD_MS 保持一致
#define CHAS_SERVO_PERIOD_MS        20    // 轮腿舵机缓动周期，20ms 一次
#define CHAS_RC_PERIOD_MS           20    // 遥控解析周期，20ms 一次

/* =========================================================
 * 5. 台阶模式
 * ========================================================= */
#define CHAS_STEP_PWM               600   // 台阶模式固定 PWM，范围 -1000..1000
#define CHAS_STICK_DEADZONE         20    // 摇杆死区：绝对值小于 20 当作 0，防漂移

/* =========================================================
 * 6. 四个轮腿舵机角度
 * 这些只是占位值，必须按实车机械结构实测修改
 * 调试时先架空车轮，避免舵机堵转烧掉
 * ========================================================= */
#define CHAS_LEG_FL_HOME            146    // 左前腿初始角，单位度
#define CHAS_LEG_FR_HOME            20    // 右前腿初始角
#define CHAS_LEG_RL_HOME            30    // 左后腿初始角
#define CHAS_LEG_RR_HOME            133    // 右后腿初始角

#define CHAS_LEG_FL_LIFT            140   // K3 左前腿抬起角
#define CHAS_LEG_FR_LIFT            160   // K3 右前腿抬起角
                                         // 前两轮一起抬，所以 FL/FR 必须一样

#define CHAS_LEG_FL_180             50     // K4 姿态：左前腿角度
#define CHAS_LEG_FR_180             112     // K4 姿态：右前腿角度
#define CHAS_LEG_RL_180             120   // K4 姿态：左后腿角度
#define CHAS_LEG_RR_180             45   // K4 姿态：右后腿角度
                                         // 前 0°/后 180° 只是占位，必须按机械实测

/* ===================== 电机/驱动 ===================== */
#define CHAS_MOTOR_PWM_MAX          8399U
// TIM1/TIM8 的 ARR=8399，对应 100% 占空比

#define CHAS_MOTOR_NO_LOAD_RPM      110.0f
// 12V 空载转速，只做参考，不要长期跑

#define CHAS_MOTOR_RATED_RPM        85.0f
// 额定转速，PID 目标一般不超过这个

#define CHAS_MAX_WHEEL_RPM          90.0f
// 软件限幅，给 85 额定留一点余量

#define CHAS_MOTOR_RATED_CURRENT_A  0.65f
// 单电机额定电流，用于电源/线径核算

#define CHAS_MOTOR_STALL_CURRENT_A  2.4f
// 单电机堵转电流，四轮同时堵转约 9.6A

#define CHAS_MOTOR_RATED_TORQUE_KGCM 3.0f
// 额定转矩，选减速比/负载核算用

#define CHAS_MOTOR_STALL_TORQUE_KGCM 12.0f
// 堵转转矩，爬台阶/过坎核算用
#endif                                   // 结束 CHAS_CONFIG_H 的包含守卫
