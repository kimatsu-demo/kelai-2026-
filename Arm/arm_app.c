#include "arm_app.h"                      // 引入机械臂应用层头文件
#include "arm_bsp_servo.h"               // 引入舵机驱动
#include "arm_bsp_step.h"                // 引入 N20 丝杆电机驱动
#include "common_config.h"               // 引入 g_rc、g_estop、键码定义

/* =========================================================
 * 应用层内部状态
 * ========================================================= */
static float s_target_f[ARM_SERVO_COUNT]; // 内部浮点目标角度，用于平滑累加
static uint8_t s_hold = 0;                // K10：1=保持最后位置，0=解锁
static uint8_t s_estop_latched = 0;       // 急停锁存，防止重复调用 Arm_Stop
static uint8_t s_grip_closed = 0;         // 抓夹状态：1=夹紧，0=松开
static uint8_t s_grip_moving = 0;         // 抓夹 N20 是否正在运行
static uint32_t s_grip_end_ms = 0;        // 抓夹本次运行结束时间

/* =========================================================
 * 摇杆死区处理
 * ========================================================= */
static int16_t ArmApp_Deadzone(int16_t v)
{
    if (v > -ARM_STICK_DEADZONE && v < ARM_STICK_DEADZONE) { // 死区内
        return 0;                        // 当作 0
    }
    return v;                            // 死区外原样返回
}

/* =========================================================
 * 把内部浮点目标同步为舵机当前角度
 * 用于初始化、解锁、急停恢复时避免跳变
 * ========================================================= */
static void ArmApp_SyncTargets(void)
{
    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
        s_target_f[i] = (float)ArmServo_GetAngle(i); // 当前角度作为新目标
    }
}

/* =========================================================
 * 内部角度解算：摇杆值 -> 浮点目标增量 -> 限幅 -> 下发舵机
 * stick 范围 -100..100，speed_deg 为满杆每 10ms 的角度增量
 * ========================================================= */
static void ArmApp_UpdateJoint(uint8_t id, int16_t stick, float speed_deg)
{
    if (stick == 0) {                    // 没有推动
        return;                          // 保持当前目标
    }

    float target = s_target_f[id] +      // 在上一目标基础上累加
                   ((float)stick / 100.0f) * speed_deg; // 按摇杆比例换算增量

    float min_deg = (float)ArmServo_GetMin(id); // 取软件下限
    float max_deg = (float)ArmServo_GetMax(id); // 取软件上限
    if (target < min_deg) {              // 超过下限
        target = min_deg;                // 钳位
    }
    if (target > max_deg) {              // 超过上限
        target = max_deg;                // 钳位
    }

    s_target_f[id] = target;             // 保存浮点目标

    int16_t out = (int16_t)(target + (target >= 0.0f ? 0.5f : -0.5f)); // 四舍五入
    ArmServo_SetAngle(id, out);          // 下发整数目标角
}

/* =========================================================
 * 按键点动：直接修改目标角度并限幅
 * ========================================================= */
static void ArmApp_NudgeJoint(uint8_t id, int16_t delta_deg)
{
    float target = s_target_f[id] + (float)delta_deg; // 当前目标加增量

    float min_deg = (float)ArmServo_GetMin(id); // 取软件下限
    float max_deg = (float)ArmServo_GetMax(id); // 取软件上限
    if (target < min_deg) {              // 超过下限
        target = min_deg;                // 钳位
    }
    if (target > max_deg) {              // 超过上限
        target = max_deg;                // 钳位
    }

    s_target_f[id] = target;             // 保存浮点目标
    int16_t out = (int16_t)(target + (target >= 0.0f ? 0.5f : -0.5f)); // 四舍五入
    ArmServo_SetAngle(id, out);          // 下发整数目标角
}

/* =========================================================
 * K7：抓夹拿取
 * 第一次按下夹紧，再按一次松开
 * N20 丝杆电机由 GPIO 直接控制方向，定时运行到时间自动停止
 * ========================================================= */
static void ArmApp_ToggleGripper(void)
{
    if (!s_grip_closed) {                // 当前是松开状态
        ArmStep_SetDir((int8_t)(ARM_GRIP_CLOSE_SIGN)); // IN1高/IN2低，朝夹紧方向转
        s_grip_closed = 1;               // 标记夹紧
    } else {                             // 当前是夹紧状态
        ArmStep_SetDir((int8_t)(-ARM_GRIP_CLOSE_SIGN)); // IN1低/IN2高，反方向松开
        s_grip_closed = 0;               // 标记松开
    }

    s_grip_end_ms = HAL_GetTick() + ARM_GRIP_RUN_MS; // 记录本次结束时间
    s_grip_moving = 1;                   // 标记正在运行
}

/* =========================================================
 * K10：机械臂保持最后位置 / 解锁
 * ========================================================= */
static void ArmApp_ToggleHold(void)
{
    if (s_hold) {                        // 当前保持中
        s_hold = 0;                      // 解锁
        ArmApp_SyncTargets();            // 用当前角度继续作为目标
    } else {                             // 当前解锁
        s_hold = 1;                      // 进入保持
        for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
            ArmServo_Hold(i);            // 目标改为当前角，立即停住
        }
        ArmStep_Stop();                  // 停止抓夹电机
        s_grip_moving = 0;               // 清除运行标志
        ArmApp_SyncTargets();            // 同步内部目标
    }
}

/* =========================================================
 * 10ms 控制：读 common 里的遥控数据，内部解算关节目标
 * ========================================================= */
static void ArmApp_Control(void)
{
    if (s_hold || g_estop) {             // 保持或急停中
        return;                          // 不接受摇杆控制
    }
    if (!g_rc.online) {                  // 遥控失联
        return;                          // 保持当前角度
    }

    int16_t lh = ArmApp_Deadzone(g_rc.lh); // 左摇杆横向
    int16_t lv = ArmApp_Deadzone(g_rc.lv); // 左摇杆纵向
    int16_t rh = ArmApp_Deadzone(g_rc.rh); // 右摇杆横向
    int16_t rv = ArmApp_Deadzone(g_rc.rv); // 右摇杆纵向

    ArmApp_UpdateJoint(ARM_SERVO_BASE,     // 云台水平旋转
                       (int16_t)(lh * ARM_BASE_AXIS_SIGN),
                       ARM_BASE_SPEED_DEG);
    ArmApp_UpdateJoint(ARM_SERVO_SHOULDER, // 大臂俯仰
                       (int16_t)(lv * ARM_SHOULDER_AXIS_SIGN),
                       ARM_SHOULDER_SPEED_DEG);
    ArmApp_UpdateJoint(ARM_SERVO_ELBOW,    // 小臂俯仰
                       (int16_t)(rv * ARM_ELBOW_AXIS_SIGN),
                       ARM_ELBOW_SPEED_DEG);
    ArmApp_UpdateJoint(ARM_SERVO_WRIST,    // 臂上第三舵机
                       (int16_t)(rh * ARM_WRIST_AXIS_SIGN),
                       ARM_WRIST_SPEED_DEG);
}

/* =========================================================
 * 初始化
 * ========================================================= */
void Arm_Init(void)
{
    ArmServo_Init();                     // 上电立刻输出 HOME 角度并启动 PWM
    ArmStep_Init();                      // 初始化 N20 抓夹引脚

    s_hold = 0;                          // 默认解锁
    s_estop_latched = 0;                 // 清除急停锁存
    s_grip_closed = 0;                   // 抓夹默认松开
    s_grip_moving = 0;                   // 抓夹未运行
    ArmApp_SyncTargets();                // 内部目标对齐上电角度
}

/* =========================================================
 * 急停停止：停止 N20，舵机保持当前位置（仍有 PWM 力矩）
 * ========================================================= */
void Arm_Stop(void)
{
    ArmStep_Stop();                      // 停止抓夹电机
    s_grip_moving = 0;                   // 清除抓夹运行标志

    for (uint8_t i = 0; i < ARM_SERVO_COUNT; i++) {
        ArmServo_Hold(i);                // 目标改为当前角，立即停住
    }
    ArmApp_SyncTargets();                // 同步内部目标
}

/* =========================================================
 * 按键处理：由底盘把 K5/K6/K7/K10 等按键转发进来
 * ========================================================= */
void Arm_OnKey(uint8_t key)
{
    if (g_estop) {                       // 急停中
        return;                          // 忽略按键
    }

    switch (key) {
    case KEY_K5:                         // 大臂前倾
        if (!s_hold) {
            ArmApp_NudgeJoint(ARM_SERVO_SHOULDER,
                              (int16_t)(ARM_KEY_SHOULDER_STEP_DEG * ARM_SHOULDER_AXIS_SIGN));
        }
        break;

    case KEY_K6:                         // 大臂后倾
        if (!s_hold) {
            ArmApp_NudgeJoint(ARM_SERVO_SHOULDER,
                              (int16_t)(-ARM_KEY_SHOULDER_STEP_DEG * ARM_SHOULDER_AXIS_SIGN));
        }
        break;

    case KEY_K7:                         // 抓夹拿取：一次夹紧，再按松开
        if (!s_hold) {
            ArmApp_ToggleGripper();
        }
        break;

    case KEY_K10:                        // 保持最后位置 / 解锁
        ArmApp_ToggleHold();
        break;

    default:                             // 其它按键暂未定义
        break;
    }
}

/* =========================================================
 * 主任务：在主循环中调用
 * ========================================================= */
void Arm_Task(void)
{
    static uint32_t t_ctrl = 0;          // 控制解算计时
    static uint32_t t_servo = 0;         // 舵机缓动计时

    uint32_t now = HAL_GetTick();        // 当前毫秒

    /* 急停状态处理 */
    if (g_estop) {                       // 急停中
        if (!s_estop_latched) {          // 首次进入急停
            s_estop_latched = 1;         // 锁存
            Arm_Stop();                  // 停止机械臂
        }
    } else if (s_estop_latched) {        // 急停解除
        s_estop_latched = 0;             // 清除锁存
        ArmApp_SyncTargets();            // 用当前角度继续，避免跳变
    }

    if (now - t_ctrl >= ARM_CTRL_PERIOD_MS) { // 10ms 控制周期
        t_ctrl = now;                    // 更新时间
        ArmApp_Control();                // 摇杆 -> 关节目标
    }

    if (now - t_servo >= ARM_SERVO_PERIOD_MS) { // 20ms 舵机周期
        t_servo = now;                   // 更新时间
        ArmServo_Task();                 // 角度缓动 + PWM 输出
    }

    /* 抓夹 N20 定时停止 */
    if (s_grip_moving) {                 // 正在运行
        if ((int32_t)(now - s_grip_end_ms) >= 0) { // 到达结束时间
            ArmStep_Stop();              // 停止电机
            s_grip_moving = 0;           // 清除运行标志
        }
    }
}
