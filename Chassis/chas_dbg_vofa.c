#include "chas_dbg_vofa.h"               // 引入 VOFA 头文件
#include "chas_app_task.h"               // 串口命令修改 PID 增益
#include <string.h>                      // 引入 memcpy
#include <stdlib.h>                      // 引入 strtof

#define VOFA_MAX_FLOATS       16          // 一帧最多 16 个 float
#define VOFA_FRAME_MAX_BYTES  (VOFA_MAX_FLOATS * 4 + 4) // 最大帧字节数

static UART_HandleTypeDef *s_vofa_uart = NULL; // VOFA 串口句柄
static uint8_t s_vofa_tx_buf[VOFA_FRAME_MAX_BYTES]; // 发送缓冲
static volatile uint8_t s_vofa_busy = 0; // 1=正在发送

/* =========================================================
 * VOFA 下滑块/命令接收解析：KP1.8M / KI0.6M / KD0.0M
 * ========================================================= */
typedef enum {
    VOFA_RX_WAIT_K = 0,                  // 等待包头 K
    VOFA_RX_WAIT_FLAG,                   // 等待 P/I/D
    VOFA_RX_WAIT_DATA                    // 等待数据，直到 M
} VofaRxState_t;

typedef enum {
    VOFA_CMD_NONE = 0,                   // 无命令
    VOFA_CMD_KP,                         // Kp
    VOFA_CMD_KI,                         // Ki
    VOFA_CMD_KD                          // Kd
} VofaCmd_t;

static uint8_t s_vofa_rx_byte = 0;       // 单字节接收缓冲
static VofaRxState_t s_vofa_rx_state = VOFA_RX_WAIT_K;
static VofaCmd_t s_vofa_cmd = VOFA_CMD_NONE;
static uint8_t s_vofa_rx_buf[32];        // 数值字符串缓冲
static uint8_t s_vofa_rx_len = 0;        // 当前长度

void Vofa_Init(UART_HandleTypeDef *huart) // 初始化
{
    s_vofa_uart = huart;                 // 保存串口句柄
    s_vofa_busy = 0;                     // 清忙标志
    s_vofa_rx_state = VOFA_RX_WAIT_K;    // 复位接收状态
    s_vofa_cmd = VOFA_CMD_NONE;          // 清命令
    s_vofa_rx_len = 0;                   // 清接收长度

    if (s_vofa_uart != NULL) {           // 串口有效
        HAL_UART_Receive_IT(s_vofa_uart, // 启动单字节中断接收
                            &s_vofa_rx_byte,
                            1);
    }
}

/* =========================================================
 * 解析一条 KP/KI/KD 命令
 * ========================================================= */
static void Vofa_ApplyCommand(void)      // 应用当前命令
{
    char *endptr = NULL;                 // strtof 结束位置
    float value;                         // 解析出的数值
    float kp, ki, kd;                    // 当前三个增益

    s_vofa_rx_buf[s_vofa_rx_len] = '\0'; // 补字符串结束符
    value = strtof((char *)s_vofa_rx_buf, &endptr); // 字符串转 float

    if (endptr == (char *)s_vofa_rx_buf) { // 没解析到数字
        return;
    }
    if (*endptr != '\0') {               // 后面还有非法字符
        return;
    }
    if (!(value >= 0.0f) || value > 1000.0f) { // 拒绝 NaN/负值/过大
        return;
    }

    ChasApp_GetPIDGains(&kp, &ki, &kd);  // 读取当前值
    switch (s_vofa_cmd) {                // 只改对应参数
    case VOFA_CMD_KP:                    // Kp
        kp = value;
        break;
    case VOFA_CMD_KI:                    // Ki
        ki = value;
        break;
    case VOFA_CMD_KD:                    // Kd
        kd = value;
        break;
    default:                             // 无命令
        return;
    }

    ChasApp_SetPIDGains(kp, ki, kd);     // 四路同步更新
}

/* =========================================================
 * 逐字节解析 VOFA 命令
 * ========================================================= */
static void Vofa_RxByte(uint8_t c)        // 处理一个接收字节
{
    switch (s_vofa_rx_state) {
    case VOFA_RX_WAIT_K:                 // 等 K
        if (c == 'K' || c == 'k') {      // 支持大小写
            s_vofa_rx_state = VOFA_RX_WAIT_FLAG;
            s_vofa_cmd = VOFA_CMD_NONE;
        }
        break;

    case VOFA_RX_WAIT_FLAG:              // 等 P/I/D
        if (c == 'P' || c == 'p') {
            s_vofa_cmd = VOFA_CMD_KP;
            s_vofa_rx_len = 0;
            s_vofa_rx_state = VOFA_RX_WAIT_DATA;
        } else if (c == 'I' || c == 'i') {
            s_vofa_cmd = VOFA_CMD_KI;
            s_vofa_rx_len = 0;
            s_vofa_rx_state = VOFA_RX_WAIT_DATA;
        } else if (c == 'D' || c == 'd') {
            s_vofa_cmd = VOFA_CMD_KD;
            s_vofa_rx_len = 0;
            s_vofa_rx_state = VOFA_RX_WAIT_DATA;
        } else {
            s_vofa_rx_state = VOFA_RX_WAIT_K;
        }
        break;

    case VOFA_RX_WAIT_DATA:              // 等数据，M 结束
        if (c == 'M' || c == 'm') {      // 包尾
            Vofa_ApplyCommand();         // 修改 PID
            s_vofa_rx_state = VOFA_RX_WAIT_K;
            s_vofa_cmd = VOFA_CMD_NONE;
            s_vofa_rx_len = 0;
        } else if (s_vofa_rx_len < sizeof(s_vofa_rx_buf) - 1) {
            s_vofa_rx_buf[s_vofa_rx_len++] = c; // 存数值字符
        } else {
            s_vofa_rx_state = VOFA_RX_WAIT_K; // 超长复位
            s_vofa_cmd = VOFA_CMD_NONE;
            s_vofa_rx_len = 0;
        }
        break;

    default:
        s_vofa_rx_state = VOFA_RX_WAIT_K;
        break;
    }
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

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // 串口收到 1 字节
{
    if (huart == s_vofa_uart) {          // 是 VOFA 串口
        Vofa_RxByte(s_vofa_rx_byte);     // 解析命令
        HAL_UART_Receive_IT(s_vofa_uart, // 继续下一字节
                            &s_vofa_rx_byte,
                            1);
    }
}
