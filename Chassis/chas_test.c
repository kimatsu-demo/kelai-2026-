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

    while (1) {
        ChasMotor_Set(CHAS_MOTOR_FL, +200);   // 20% 正转
        HAL_Delay(20);
        ChasMotor_Set(CHAS_MOTOR_FL, -200);   // 20% 反转
        HAL_Delay(20);
        // ChasMotor_Set(0);
       // ChasMotor_Set(CHAS_MOTOR_FL, 0);
       // HAL_Delay(500);

       // ChasMotor_Set(CHAS_MOTOR_FL, -200);
        //HAL_Delay(1500);

      //  ChasMotor_Set(CHAS_MOTOR_FL, 0);
       // HAL_Delay(500);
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
    ChasServo_Init();

    while (1) {
        for (uint8_t i = 0; i < CHAS_SERVO_COUNT; i++) {
            ChasServo_SetAngle(i, 0);
        }
        for (uint8_t t = 0; t < 100; t++) {
            ChasServo_Task();
            HAL_Delay(20);
        }

        for (uint8_t i = 0; i < CHAS_SERVO_COUNT; i++) {
            ChasServo_SetAngle(i, 180);
        }
        for (uint8_t t = 0; t < 100; t++) {
            ChasServo_Task();
            HAL_Delay(20);
        }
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

void ChasTest_Run(uint8_t mode)
{
    switch (mode) {
    case CHAS_TEST_MOTOR:      Test_Motor();      break;
    case CHAS_TEST_ENCODER:    Test_Encoder();    break;
    case CHAS_TEST_SERVO:      Test_Servo();      break;
    case CHAS_TEST_RC:         Test_RC();         break;
    case CHAS_TEST_KINEMATICS: Test_Kinematics(); break;
    default:                   Test_Motor();      break;
    }
}
