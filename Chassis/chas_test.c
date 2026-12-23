#include "chas_test.h"
#include "chas_config.h"
#include "chas_bsp_motor.h"
#include "chas_bsp_servo.h"
#include "chas_bsp_rc.h"
#include "chas_alg_kinematics.h"
#include "chas_dbg_vofa.h"
#include "usart.h"

/* 遥控器直接控制 FL/FR 转速的测试参数 */
#define TEST_RC_MOTOR_MAX_PWM   600   // 最大 60% 占空比，先保守测试
#define TEST_RC_MOTOR_RAMP      40    // 每 20ms 最大变化 40/1000，约 300ms 到满速

static void Test_Motor(void)
{
    ChasMotor_Init();
    ChasMotor_Set(CHAS_MOTOR_FL, +800);   // 80% 正转（cmd 800/1000）
    ChasMotor_Set(CHAS_MOTOR_FR, +800);   // 80% 正转，测试同一块 TB6612 的 B 通道
    while (1) {
    
    //HAL_Delay(20);



}
}

/* =========================================================
 * 遥控器直接控制左前/右前电机转速
 * 左摇杆纵向：前推正转，后拉反转
 * K9：使能/停止；K2：急停
 * 当前只有一块 TB6612，因此只驱动 FL、FR
 * ========================================================= */
static void Test_RC_Motor(void)
{
    ChasMotor_Init();
    ChasRC_Init();
    Vofa_Init(&huart1);

    uint8_t armed = 0;
    int16_t cmd = 0;

    while (1) {
        ChasRC_Task();

        uint8_t online = ChasRC_IsOnline();
        uint8_t key = ChasRC_GetKey();

        /* 遥控丢包时必须先停，恢复后要重新按 K9 */
        if (!online) {
            armed = 0;
        }

        if (key == KEY_K2) {
            armed = 0;
        } else if (key == KEY_K9 && online) {
            armed = !armed;
        }

        if (!online || !armed) {
            cmd = 0;
        } else {
            int16_t lv = ChasRC_GetLV();

            if (lv > -CHAS_STICK_DEADZONE && lv < CHAS_STICK_DEADZONE) {
                lv = 0;
            }

            int16_t target = (int16_t)((int32_t)lv * TEST_RC_MOTOR_MAX_PWM / 100);

            if (target > cmd) {
                cmd += TEST_RC_MOTOR_RAMP;
                if (cmd > target) {
                    cmd = target;
                }
            } else if (target < cmd) {
                cmd -= TEST_RC_MOTOR_RAMP;
                if (cmd < target) {
                    cmd = target;
                }
            }
        }

        ChasMotor_Set(CHAS_MOTOR_FL, cmd);
        ChasMotor_Set(CHAS_MOTOR_FR, cmd);

        float data[6] = {
            (float)ChasRC_GetLV(),
            (float)cmd,
            ChasEncoder_GetRPM(CHAS_MOTOR_FL, 0.02f),
            ChasEncoder_GetRPM(CHAS_MOTOR_FR, 0.02f),
            (float)online,
            (float)armed
        };
        Vofa_SendFloats(data, 6);
        HAL_Delay(20);
    }
}

static void Test_Encoder(void)
{
    ChasMotor_Init();
    Vofa_Init(&huart1);

    while (1) {
        float rpm[4];

        for (uint8_t i = 0; i < 4; i++) {
            rpm[i] = ChasEncoder_GetRPM(i, 0.05f);
        }

        Vofa_SendFloats(rpm, 4);
        HAL_Delay(50);
    }
}

static void Test_Servo(void)
{
    ChasServo_Init();                          // 启动四路 50Hz PWM，先输出 90°
  // ChasServo_SetAngle(CHAS_SERVO_FL, 146);       // 左前 146时轮腿垂直于底盘，数值越大轮腿越向内，PE5
 ChasServo_SetAngle(CHAS_SERVO_FL, 50);        // 左前 50时轮腿平行于底盘
  
   // ChasServo_SetAngle(CHAS_SERVO_FR, 20);       // 右前 20时轮腿垂直于底盘，数值越小轮腿越向内，PE6
   ChasServo_SetAngle(CHAS_SERVO_FR, 112);       // 右前112 时轮腿平行于底盘
   // ChasServo_SetAngle(CHAS_SERVO_FR, 160);      //上台阶（预计160）

  ChasServo_SetAngle(CHAS_SERVO_RL, 30);        // 左后 30时轮腿垂直于底盘，数值越小轮腿越向内，PB14
   //ChasServo_SetAngle(CHAS_SERVO_RL, 120);       // 左后 120时轮腿平行于底盘，130底盘可能贴地

   ChasServo_SetAngle(CHAS_SERVO_RR, 133);     // 右后 133时轮腿垂直于底盘，数值越大轮腿越向内，PB15
    //ChasServo_SetAngle(CHAS_SERVO_RR, 45);      // 右后 45时轮腿平行于底盘
    while (1) {
        ChasServo_Task();                      // 更新舵机 PWM
        HAL_Delay(20);                         // 20ms 周期
    }
}

static void Test_RC(void)
{
    ChasRC_Init();
    Vofa_Init(&huart1);

    while (1) {
        ChasRC_Task();

        float data[6] = {
            (float)ChasRC_GetLH(),
            (float)ChasRC_GetLV(),
            (float)ChasRC_GetRH(),
            (float)ChasRC_GetRV(),
            (float)ChasRC_GetKey(),
            (float)ChasRC_IsOnline()
        };

        Vofa_SendFloats(data, 6);
        HAL_Delay(20);
    }
}

static void Test_Kinematics(void)
{
    ChasKinematics_Init(CHAS_WHEEL_DIAMETER_M,
                        CHAS_TRACK_M,
                        CHAS_WHEELBASE_M);
    Vofa_Init(&huart1);

    while (1) {
        float rpm[4];

        // 前进
        ChasKinematics_CalcWheelRpm(0.2f, 0.0f, 0.0f, rpm);
        Vofa_SendFloats(rpm, 4);
        HAL_Delay(1000);

        // 左横移
        ChasKinematics_CalcWheelRpm(0.0f, 0.2f, 0.0f, rpm);
        Vofa_SendFloats(rpm, 4);
        HAL_Delay(1000);

        // 逆时针自转
        ChasKinematics_CalcWheelRpm(0.0f, 0.0f, 0.5f, rpm);
        Vofa_SendFloats(rpm, 4);
        HAL_Delay(1000);
    }
}

/* VOFA 独立测试：发送固定 1/2/3/4，用来先确认串口和 VOFA 配置 */
static void Test_Vofa(void)
{
    float value[4] = {1.0f, 2.0f, 3.0f, 4.0f};

    Vofa_Init(&huart1);

    while (1) {
        Vofa_SendFloats(value, 4);
        HAL_Delay(100);
    }
}

void ChasTest_Run(uint8_t mode)
{
    switch (mode) {
    case CHAS_TEST_MOTOR:      Test_Motor();      break;
    case CHAS_TEST_ENCODER:    Test_Encoder();    break;
    case CHAS_TEST_SERVO:      Test_Servo();      break;
    case CHAS_TEST_RC:         Test_RC();         break;
    case CHAS_TEST_KINEMATICS: Test_Kinematics(); break;
    case CHAS_TEST_VOFA:       Test_Vofa();       break;
    case CHAS_TEST_RC_MOTOR:   Test_RC_Motor();   break;
    default:                   Test_Motor();      break;
    }
}
