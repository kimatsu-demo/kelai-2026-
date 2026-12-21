#include "chas_app_task.h"                 // 引入本模块头文件
#include "chas_config.h"                   // 引入底盘参数
#include "chas_bsp_motor.h"                // 电机/编码器
#include "chas_bsp_servo.h"                // 四个轮腿舵机
#include "chas_bsp_rc.h"                   // NRF 遥控
#include "chas_alg_kinematics.h"           // 麦轮解算
#include "chas_alg_pid.h"                  // 速度环 PID
#include "chas_dbg_vofa.h"                 // VOFA 调试
#include "chas_test.h"                     // 底盘测试模式开关
#include "usart.h"                         // huart1
#include <stddef.h>                        // 引入 NULL

/* =========================================================
 * 搭档的 Arm 接口，先给弱定义，保证 Chassis 单独编译
 * ========================================================= */
__weak void Arm_Init(void) {}              // 机械臂初始化
__weak void Arm_Task(void) {}              // 机械臂任务
__weak void Arm_Stop(void) {}              // 急停时停止机械臂
__weak void Arm_OnKey(uint8_t key) { (void)key; } // 右半区按键

volatile uint8_t g_estop = 0;              // 全局软件急停：1=急停

/* =========================================================
 * 底盘运行状态
 * ========================================================= */
static ChassisMode_t s_mode = CHASSIS_MODE_FLAT; // 当前模式：平地/台阶
static uint8_t s_enabled = 0;              // 底盘使能：1=可输出
static uint8_t s_front_lift = 0;           // K3 前轮抬起标志
static uint8_t s_leg_180 = 0;              // K4 180° 姿态标志

static ChasPID_t s_pid[CHAS_MOTOR_COUNT];  // 四路速度 PID
static float s_target_rpm[CHAS_MOTOR_COUNT]; // 四轮目标 RPM
static float s_actual_rpm[CHAS_MOTOR_COUNT]; // 四轮实际 RPM
static float s_pwm[CHAS_MOTOR_COUNT];      // 四轮 PWM，给 VOFA 看

/* =========================================================
 * 四个轮腿回中
 * ========================================================= */
static void ChasApp_LegsHome(void)         // 四轮腿回初始角
{
    ChasServo_SetAngle(CHAS_SERVO_FL, CHAS_LEG_FL_HOME); // 左前
    ChasServo_SetAngle(CHAS_SERVO_FR, CHAS_LEG_FR_HOME); // 右前
    ChasServo_SetAngle(CHAS_SERVO_RL, CHAS_LEG_RL_HOME); // 左后
    ChasServo_SetAngle(CHAS_SERVO_RR, CHAS_LEG_RR_HOME); // 右后
}

/* =========================================================
 * 前两轮抬起
 * ========================================================= */
static void ChasApp_LegsFrontLift(void)    // 前两轮抬起
{
    ChasServo_SetAngle(CHAS_SERVO_FL, CHAS_LEG_FL_LIFT); // 左前
    ChasServo_SetAngle(CHAS_SERVO_FR, CHAS_LEG_FR_LIFT); // 右前
}

/* =========================================================
 * 前后腿 180°
 * ========================================================= */
static void ChasApp_Legs180(void)          // 180° 姿态
{
    ChasServo_SetAngle(CHAS_SERVO_FL, CHAS_LEG_FL_180); // 左前
    ChasServo_SetAngle(CHAS_SERVO_FR, CHAS_LEG_FR_180); // 右前
    ChasServo_SetAngle(CHAS_SERVO_RL, CHAS_LEG_RL_180); // 左后
    ChasServo_SetAngle(CHAS_SERVO_RR, CHAS_LEG_RR_180); // 右后
}

/* =========================================================
 * 摇杆死区
 * ========================================================= */
static int16_t ChasApp_Deadzone(int16_t v) // 摇杆死区处理
{
    if (v > -CHAS_STICK_DEADZONE && v < CHAS_STICK_DEADZONE) { // 在死区内
        return 0;                          // 当作 0
    }
    return v;                              // 死区外原样返回
}

/* =========================================================
 * 初始化
 * ========================================================= */
void ChasApp_Init(void)                    // 初始化底盘
{
#if (CHAS_TEST_MODE != CHAS_TEST_NONE)     // 测试模式
    ChasTest_Run(CHAS_TEST_MODE);          // 进入测试函数，不返回
#endif

    ChasMotor_Init();                      // 电机 PWM + 编码器
    ChasServo_Init();                      // 四路轮腿舵机
    ChasRC_Init();                         // NRF 遥控

    ChasKinematics_Init(CHAS_WHEEL_DIAMETER_M, // 轮径
                        CHAS_TRACK_M,      // 左右轮距
                        CHAS_WHEELBASE_M); // 前后轮距

    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 四路 PID
        ChasPID_Init(&s_pid[i],            // PID 对象
                     CHAS_PID_KP,          // Kp
                     CHAS_PID_KI,          // Ki
                     CHAS_PID_KD,          // Kd
                     CHAS_PID_OUT_MAX);    // 输出限幅
        s_target_rpm[i] = 0.0f;            // 目标清零
        s_actual_rpm[i] = 0.0f;            // 实际清零
        s_pwm[i] = 0.0f;                   // PWM 清零
    }

    s_mode = CHASSIS_MODE_FLAT;            // 默认平地模式
    s_enabled = 0;                         // 默认不使能
    s_front_lift = 0;                      // 默认不抬前轮
    s_leg_180 = 0;                         // 默认不是 180°
    g_estop = 0;                           // 清软件急停

    ChasApp_LegsHome();                    // 四轮腿回中
    Vofa_Init(&huart1);                    // 绑定 USART1 给 VOFA
}

/* =========================================================
 * VOFA 在线修改四路 PID
 * kp/ki/kd 从串口命令 KP1.8M / KI0.6M / KD0.0M 解析后传入
 * ========================================================= */
void ChasApp_SetPIDGains(float kp, float ki, float kd)
{
    if (kp < 0.0f) { kp = 0.0f; }          // 防止负增益
    if (ki < 0.0f) { ki = 0.0f; }
    if (kd < 0.0f) { kd = 0.0f; }
    if (kp > 1000.0f) { kp = 1000.0f; }    // 防止过大
    if (ki > 1000.0f) { ki = 1000.0f; }
    if (kd > 1000.0f) { kd = 1000.0f; }

    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 四路同步
        ChasPID_SetGains(&s_pid[i], kp, ki, kd);     // 只改增益，不清积分
    }
}

void ChasApp_GetPIDGains(float *kp, float *ki, float *kd)
{
    if (kp != NULL) { *kp = s_pid[0].kp; } // 四路增益相同，取第一路
    if (ki != NULL) { *ki = s_pid[0].ki; }
    if (kd != NULL) { *kd = s_pid[0].kd; }
}

/* =========================================================
 * 使能/失能
 * ========================================================= */
static void ChasApp_Enable(uint8_t enable) // 使能或失能
{
    s_enabled = enable ? 1 : 0;            // 保存状态

    if (s_enabled) {                       // 使能
        for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 四路
            float actual = ChasEncoder_GetRPM(i, CHAS_CONTROL_DT_S); // 读实际
            ChasPID_Reset(&s_pid[i], actual); // 用当前实际值复位 PID
        }
    } else {                               // 失能
        ChasMotor_CoastAll();              // 四轮滑行
    }
}

/* =========================================================
 * K1：平地/台阶
 * ========================================================= */
static void ChasApp_ToggleMode(void)       // 切换模式
{
    if (s_mode == CHASSIS_MODE_FLAT) {     // 当前平地
        s_mode = CHASSIS_MODE_STEP;        // 切台阶
    } else {                               // 当前台阶
        s_mode = CHASSIS_MODE_FLAT;        // 切平地
    }
    ChasMotor_CoastAll();                  // 切换时先停
}

/* =========================================================
 * K3：前轮抬起 / 四轮全回中
 * ========================================================= */
static void ChasApp_ToggleFrontLift(void)  // K3
{
    if (s_leg_180) {                       // 如果当前是 180°
        s_leg_180 = 0;                     // 清 180°
        s_front_lift = 0;                  // 清前抬
        ChasApp_LegsHome();                // 四轮回中
        return;                            // 结束
    }

    if (!s_front_lift) {                   // 当前没抬
        s_front_lift = 1;                  // 标记抬起
        ChasApp_LegsFrontLift();           // 前两轮抬起
    } else {                               // 当前已抬
        s_front_lift = 0;                  // 清标志
        ChasApp_LegsHome();                // 四轮全回中
    }
}

/* =========================================================
 * K4：180° / 回中
 * ========================================================= */
static void ChasApp_ToggleLeg180(void)     // K4
{
    if (s_front_lift) {                    // 如果前轮抬着
        s_front_lift = 0;                  // 先清前抬
        s_leg_180 = 0;                     // 清 180°
        ChasApp_LegsHome();                // 回中
        return;                            // 结束
    }

    s_leg_180 = !s_leg_180;                // 切换 180°
    if (s_leg_180) {                       // 进入 180°
        ChasApp_Legs180();                 // 设置四轮角度
    } else {                               // 退出 180°
        ChasApp_LegsHome();                // 回中
    }
}

/* =========================================================
 * 按键分发
 * ========================================================= */
static void ChasApp_KeyDispatch(void)      // 20ms 调用
{
    uint8_t key = ChasRC_GetKey();         // 取键码
    if (key == COMMON_KEY_NONE) {          // 没有按键
        return;                            // 直接返回
    }

    switch (key) {
    case KEY_K1:                           // 平地/台阶
        ChasApp_ToggleMode();
        break;

    case KEY_K2:                           // 软件急停
        if (g_estop == 0) {                // 当前正常
            g_estop = 1;                   // 进入急停
            ChasApp_Enable(0);             // 失能底盘
            ChasMotor_CoastAll();          // 四轮滑行
            Arm_Stop();                    // 停机械臂
        } else {                           // 当前急停
            g_estop = 0;                   // 解除急停
            ChasApp_Enable(0);             // 仍保持失能，等 K9
        }
        break;

    case KEY_K3:                           // 前轮抬起/全回中
        ChasApp_ToggleFrontLift();
        break;

    case KEY_K4:                           // 180°/回中
        ChasApp_ToggleLeg180();
        break;

    case KEY_K9:                           // 底盘使能/停止
        if (g_estop) {                     // 急停中
            break;                         // 不允许使能
        }
        ChasApp_Enable(!s_enabled);        // 切换使能
        break;

    default:                               // K5/K6/K7/K8/K10/K11/K12
        Arm_OnKey(key);                    // 全部转发给机械臂
        break;
    }
}

/* =========================================================
 * 10ms 控制
 * ========================================================= */
static void ChasApp_ControlTask(void)      // 速度环/固定 PWM
{
    if (g_estop || !s_enabled) {           // 急停或未使能
        ChasMotor_CoastAll();              // 四轮滑行
        for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 清调试量
            s_target_rpm[i] = 0.0f;
            s_actual_rpm[i] = 0.0f;
            s_pwm[i] = 0.0f;
        }
        return;                            // 结束
    }

    int16_t lv = ChasApp_Deadzone(ChasRC_GetLV()); // 左杆纵向
    int16_t lh = ChasApp_Deadzone(ChasRC_GetLH()); // 左杆横向
    int16_t rh = ChasApp_Deadzone(ChasRC_GetRH()); // 右杆横向

    /* 台阶模式：只看前后，固定 PWM，四轮同向 */
    if (s_mode == CHASSIS_MODE_STEP) {
        int16_t pwm = 0;                   // 固定 PWM
        if (lv > 0) {                      // 前拨
            pwm = CHAS_STEP_PWM;           // 正转
        } else if (lv < 0) {               // 后拨
            pwm = -CHAS_STEP_PWM;          // 反转
        }
        for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) { // 四轮
            s_target_rpm[i] = 0.0f;        // 台阶模式不用 PID
            s_actual_rpm[i] = 0.0f;
            s_pwm[i] = (float)pwm;
            ChasMotor_Set(i, pwm);         // 直接给 PWM
        }
        return;                            // 结束
    }

    /* 平地模式：摇杆 -> vx/vy/wz -> 麦轮解算 -> PID */
    float vx = ((float)lv / 100.0f) * CHAS_MAX_LINEAR_MPS; // 前后
    float vy = -((float)lh / 100.0f) * CHAS_MAX_LINEAR_MPS; // 左右，左为正
    float wz = -((float)rh / 100.0f) * CHAS_MAX_ANGULAR_RADPS; // 逆时针为正

    ChasKinematics_CalcWheelRpm(vx, vy, wz, s_target_rpm); // 解算目标 RPM
    ChasKinematics_ClampWheelRpm(s_target_rpm, CHAS_MAX_WHEEL_RPM); // 限幅

    for (uint8_t i = 0; i < CHAS_MOTOR_COUNT; i++) {
    s_actual_rpm[i] = ChasEncoder_GetRPM(i, CHAS_CONTROL_DT_S);

#if (CHAS_USE_PID)
    /* 速度环 PID */
    s_pwm[i] = ChasPID_Update(&s_pid[i],
                              s_target_rpm[i],
                              s_actual_rpm[i],
                              CHAS_CONTROL_DT_S);
#else
    /* 开环：只把目标 RPM 按比例换成 PWM，不用编码器反馈 */
    s_pwm[i] = s_target_rpm[i] * CHAS_OPENLOOP_PWM_MAX / CHAS_MAX_WHEEL_RPM;

    if (s_pwm[i] > CHAS_OPENLOOP_PWM_MAX) {
        s_pwm[i] = CHAS_OPENLOOP_PWM_MAX;
    }
    if (s_pwm[i] < -CHAS_OPENLOOP_PWM_MAX) {
        s_pwm[i] = -CHAS_OPENLOOP_PWM_MAX;
    }
#endif

    ChasMotor_Set(i, (int16_t)s_pwm[i]);
}
}

/* =========================================================
 * 主任务
 * ========================================================= */
void ChasApp_Task(void)                    // 主循环调用
{
    static uint32_t t_rc = 0;              // 遥控计时
    static uint32_t t_ctrl = 0;            // 控制计时
    static uint32_t t_servo = 0;           // 舵机计时
    static uint32_t t_vofa = 0;            // VOFA 计时

    uint32_t now = HAL_GetTick();          // 当前毫秒

    if (now - t_rc >= CHAS_RC_PERIOD_MS) { // 20ms
        t_rc = now;                        // 更新时间
        ChasRC_Task();                     // 收遥控
        ChasApp_KeyDispatch();             // 处理按键
    }

    if (now - t_servo >= CHAS_SERVO_PERIOD_MS) { // 20ms
        t_servo = now;                     // 更新时间
        ChasServo_Task();                  // 舵机缓动
    }

    if (now - t_ctrl >= CHAS_CONTROL_PERIOD_MS) { // 10ms
        t_ctrl = now;                      // 更新时间
        ChasApp_ControlTask();             // 速度环
    }

    if (now - t_vofa >= 50) {              // 20Hz
        t_vofa = now;                      // 更新时间
        Vofa_SendChassis(                  // 发 VOFA
            (float)ChasRC_GetLV() / 100.0f,
            (float)ChasRC_GetLH() / 100.0f,
            (float)ChasRC_GetRH() / 100.0f,
            s_target_rpm,
            s_actual_rpm,
            s_pwm);
    }
}
