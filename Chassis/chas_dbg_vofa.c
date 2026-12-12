#include "chas_dbg_vofa.h"               // 引入 VOFA 头文件
#include <string.h>                      // 引入 memcpy

#define VOFA_MAX_FLOATS       16          // 一帧最多 16 个 float
#define VOFA_FRAME_MAX_BYTES  (VOFA_MAX_FLOATS * 4 + 4) // 最大帧字节数

static UART_HandleTypeDef *s_vofa_uart = NULL; // VOFA 串口句柄
static uint8_t s_vofa_tx_buf[VOFA_FRAME_MAX_BYTES]; // 发送缓冲
static volatile uint8_t s_vofa_busy = 0; // 1=正在发送

void Vofa_Init(UART_HandleTypeDef *huart) // 初始化
{
    s_vofa_uart = huart;                 // 保存串口句柄
    s_vofa_busy = 0;                     // 清忙标志
}

void Vofa_SendFloats(const float *data, uint8_t count) // 发送 float 数组
{
    if (s_vofa_uart == NULL) {           // 未初始化
        return;                          // 直接返回
    }
    if (data == NULL) {                  // 空指针
        return;                          // 直接返回
    }
    if (count == 0 || count > VOFA_MAX_FLOATS) { // 数量非法
        return;                          // 直接返回
    }
    if (s_vofa_busy) {                   // 上一帧未发完
        return;                          // 丢帧，避免覆盖
    }

    uint8_t *p = s_vofa_tx_buf;          // 写指针
    for (uint8_t i = 0; i < count; i++) { // 逐个 float
        memcpy(p, &data[i], 4);          // 拷贝 4 字节
        p += 4;                          // 后移
    }

    *p++ = 0x00;                         // JustFloat 帧尾
    *p++ = 0x00;                         // 帧尾
    *p++ = 0x80;                         // 帧尾
    *p++ = 0x7F;                         // 帧尾

    s_vofa_busy = 1;                     // 标记忙
    if (HAL_UART_Transmit_DMA(s_vofa_uart, // DMA 发送
                              s_vofa_tx_buf,
                              (uint16_t)(p - s_vofa_tx_buf)) != HAL_OK) {
        s_vofa_busy = 0;                 // 启动失败清忙
    }
}

void Vofa_SendChassis(float vx, float vy, float wz, // 底盘数据
                      const float target_rpm[4],
                      const float actual_rpm[4],
                      const float pwm[4])
{
    if (target_rpm == NULL || actual_rpm == NULL || pwm == NULL) { // 空指针
        return;                          // 直接返回
    }

    float frame[15];                     // 3 + 4 + 4 + 4 = 15
    frame[0] = vx;                       // 通道 0
    frame[1] = vy;                       // 通道 1
    frame[2] = wz;                       // 通道 2

    for (uint8_t i = 0; i < 4; i++) {    // 四轮
        frame[3 + i] = target_rpm[i];    // 通道 3..6
        frame[7 + i] = actual_rpm[i];    // 通道 7..10
        frame[11 + i] = pwm[i];          // 通道 11..14
    }

    Vofa_SendFloats(frame, 15);          // 发送
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) // DMA 发送完成
{
    if (huart == s_vofa_uart) {          // 是 VOFA 串口
        s_vofa_busy = 0;                 // 清忙
    }
}
