#include "chas_test.h"
#include "chas_config.h"
#include "chas_bsp_motor.h"
#include "chas_bsp_servo.h"
#include "chas_bsp_rc.h"
#include "chas_alg_kinematics.h"
#include "chas_dbg_vofa.h"
#include "usart.h"

static void Test_Motor(void)
{
    ChasMotor_Init();
    ChasMotor_Set(CHAS_MOTOR_FL, +800);   // 40% 正转
    while (1) {
    //ChasMotor_Set(CHAS_MOTOR_RL, +800);   // 40% 正转
    //HAL_Delay(20);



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
   ChasServo_SetAngle(CHAS_SERVO_FL, 146);       // 左前 146时轮腿垂直于底盘，数值越大轮腿越向内，PE5
  // ChasServo_SetAngle(CHAS_SERVO_FL, 50);        // 左前 50时轮腿平行于底盘
  
    ChasServo_SetAngle(CHAS_SERVO_FR, 20);       // 右前 20时轮腿垂直于底盘，数值越小轮腿越向内，PE6
   //ChasServo_SetAngle(CHAS_SERVO_FR, 112);       // 右前112 时轮腿平行于底盘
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
    default:                   Test_Motor();      break;
    }
}
