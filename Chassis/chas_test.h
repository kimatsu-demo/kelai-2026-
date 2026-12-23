#ifndef CHAS_TEST_H
#define CHAS_TEST_H

#include <stdint.h>                    // 引入 uint8_t

#define CHAS_TEST_NONE        0
#define CHAS_TEST_MOTOR       1
#define CHAS_TEST_ENCODER     2
#define CHAS_TEST_SERVO       3
#define CHAS_TEST_RC          4
#define CHAS_TEST_KINEMATICS  5
#define CHAS_TEST_VOFA        6
#define CHAS_TEST_RC_MOTOR    7

/* 默认关闭测试；测试时只改这一行，main.c 不再改 */
#ifndef CHAS_TEST_MODE
#define CHAS_TEST_MODE    CHAS_TEST_RC
#endif

void ChasTest_Run(uint8_t mode);   // 进入后不返回

#endif
