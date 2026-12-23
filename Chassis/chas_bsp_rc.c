#include "chas_bsp_rc.h"                   // 引入本模块头文件
#include "chas_config.h"                   // 引入底盘配置
#include <string.h>                        // 引入 memset

extern SPI_HandleTypeDef hspi1;            // CubeMX 生成的 SPI1 句柄

volatile RC_Data_t g_rc;                   // 全局遥控数据，定义在这里

/* =========================================================
 * NRF24L01 片选/使能宏
 * CSN = PA4，低有效
 * CE  = PE3，高有效
 * ========================================================= */
#define NRF_CSN_LOW()   HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_RESET) // CSN 拉低
#define NRF_CSN_HIGH()  HAL_GPIO_WritePin(NRF_CSN_GPIO_Port, NRF_CSN_Pin, GPIO_PIN_SET)   // CSN 拉高
#define NRF_CE_LOW()    HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_RESET)   // CE 拉低
#define NRF_CE_HIGH()   HAL_GPIO_WritePin(NRF_CE_GPIO_Port, NRF_CE_Pin, GPIO_PIN_SET)     // CE 拉高

/* =========================================================
 * SPI 收发一个字节
 * ========================================================= */
static uint8_t NRF_Spi(uint8_t tx)         // 发送一个字节并接收一个字节
{
    uint8_t rx = 0;                        // 接收缓冲
    HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 10); // 全双工收发
    return rx;                             // 返回 MISO 数据
}

/* =========================================================
 * 读寄存器
 * ========================================================= */
static uint8_t NRF_ReadReg(uint8_t reg)    // 读一个寄存器
{
    NRF_CSN_LOW();                         // 选中 NRF
    NRF_Spi(reg);                          // 发送读命令：R_REGISTER = 0x00，低5位为寄存器地址
    uint8_t val = NRF_Spi(0xFF);           // 读回数据
    NRF_CSN_HIGH();                        // 释放 NRF
    return val;                            // 返回寄存器值
}

/* =========================================================
 * 写寄存器
 * ========================================================= */
static void NRF_WriteReg(uint8_t reg, uint8_t val) // 写一个寄存器
{
    NRF_CSN_LOW();                         // 选中 NRF
    NRF_Spi(reg | 0x20);                   // 发送写命令
    NRF_Spi(val);                          // 写数据
    NRF_CSN_HIGH();                        // 释放 NRF
}

/* =========================================================
 * 连续写寄存器
 * ========================================================= */
static void NRF_WriteBuf(uint8_t reg, const uint8_t *buf, uint8_t len) // 连续写
{
    NRF_CSN_LOW();                         // 选中 NRF
    NRF_Spi(reg | 0x20);                   // 发送写命令
    for (uint8_t i = 0; i < len; i++) {    // 逐个字节
        NRF_Spi(buf[i]);                   // 写入
    }
    NRF_CSN_HIGH();                        // 释放 NRF
}

/* =========================================================
 * NRF 初始化
 * ========================================================= */
static void NRF_Init(void)                 // 初始化 NRF24L01
{
    NRF_CE_LOW();                          // 先停止收发
    HAL_Delay(10);                         // 等待上电稳定

    const uint8_t addr[5] = {0x11, 0x22, 0x33, 0x44, 0x55}; // 地址

    /* 按 NRF24L01 手册 Rx 初始化顺序：地址宽度 -> 地址 ->
       EN_AA / EN_RXADDR / RF_CH / RX_PW_P0 / RF_SETUP -> CONFIG 最后 */
    NRF_WriteReg(0x03, 0x03);              // SETUP_AW：5字节地址
    NRF_WriteBuf(0x0A, addr, 5);           // 1) RX_ADDR_P0
    NRF_WriteReg(0x01, 0x01);              // 2) EN_AA：只开 Pipe0 自动应答
    NRF_WriteReg(0x02, 0x01);              // 3) EN_RXADDR：只开 Pipe0
    NRF_WriteReg(0x05, 40);                // 4) RF_CH：手册示例通道40
    NRF_WriteReg(0x11, 32);                // 5) RX_PW_P0：32字节负载
    NRF_WriteReg(0x06, 0x07);              // 6) RF_SETUP：手册示例0x07
    NRF_WriteReg(0x04, 0x1A);              // SETUP_RETR：500us，10次重发
    NRF_WriteBuf(0x10, addr, 5);           // TX_ADDR：与接收地址一致
    NRF_WriteReg(0x07, 0x70);              // 清所有中断标志

    NRF_WriteReg(0x00, 0x0F);              // 7) CONFIG：CRC2、上电、RX
    NRF_CE_HIGH();                         // 进入接收模式
}

/* =========================================================
 * 查询是否收到数据
 * ========================================================= */
static uint8_t NRF_Poll(uint8_t *buf, uint8_t len) // 查询 RX FIFO
{
    uint8_t status = NRF_ReadReg(0x07);    // 读 STATUS
    if ((status & 0x40) == 0) {            // RX_DR 没置位
        return 0;                          // 没有新数据
    }

    NRF_CSN_LOW();                         // 选中 NRF
    NRF_Spi(0x61);                         // R_RX_PAYLOAD
    for (uint8_t i = 0; i < len; i++) {    // 读负载
        buf[i] = NRF_Spi(0xFF);
    }
    NRF_CSN_HIGH();                        // 释放 NRF

    NRF_CE_LOW();                          // 写 STATUS 前先退出 RX
    NRF_WriteReg(0x07, 0x40);              // 清 RX_DR
    NRF_CE_HIGH();                         // 恢复 RX
    return 1;                              // 收到一包
}

/* =========================================================
 * 初始化
 * ========================================================= */
void ChasRC_Init(void)                     // 初始化遥控
{
    memset((void *)&g_rc, 0, sizeof(g_rc)); // 清空遥控数据
    NRF_Init();                            // 初始化 NRF
}

/* =========================================================
 * 20ms 任务
 * ========================================================= */
void ChasRC_Task(void)                     // 收包并更新 g_rc
{
    uint8_t buf[COMMON_RC_PACKET_LEN];     // 接收缓冲

    if (NRF_Poll(buf, sizeof(buf)) != 0) { // 收到一包
        if (buf[0] == COMMON_RC_ID) {      // ID 正确
            uint8_t crc = 0;               // 校验和
            for (uint8_t i = 0; i < 7; i++) { // 前 7 字节异或
                crc ^= buf[i];
            }

            if (crc == buf[7]) {           // 校验通过
                g_rc.lh = (int16_t)(int8_t)buf[1]; // 左横，遥控端是 int8_t，先按有符号数解释
                g_rc.lv = (int16_t)(int8_t)buf[2]; // 左纵
                g_rc.rh = (int16_t)(int8_t)buf[3]; // 右横
                g_rc.rv = (int16_t)(int8_t)buf[4]; // 右纵
                g_rc.online = 1;           // 标记在线

                static uint8_t last_key = 0; // 上一次键码
                if (buf[5] != 0 && buf[5] != last_key) { // 新按键
                    g_rc.key = buf[5];     // 保存键码
                }
                last_key = buf[5];         // 更新上次键码
            }
        }
    }

    static uint32_t last_ok = 0;           // 上次收包时间
    if (g_rc.online) {                     // 如果在线
        last_ok = HAL_GetTick();           // 更新时间
    }

    if ((HAL_GetTick() - last_ok) > RC_TIMEOUT_MS) { // 超时
        g_rc.lh = 0;                       // 摇杆清零
        g_rc.lv = 0;
        g_rc.rh = 0;
        g_rc.rv = 0;
        g_rc.key = 0;                      // 键码清零
        g_rc.online = 0;                   // 标记离线
    }
}

/* =========================================================
 * 读取键码，读后清零
 * ========================================================= */
uint8_t ChasRC_GetKey(void)                // 取键码
{
    uint8_t key = g_rc.key;                // 暂存
    g_rc.key = 0;                          // 清零
    return key;                            // 返回
}

int16_t ChasRC_GetLH(void) { return g_rc.lh; } // 左横
int16_t ChasRC_GetLV(void) { return g_rc.lv; } // 左纵
int16_t ChasRC_GetRH(void) { return g_rc.rh; } // 右横
int16_t ChasRC_GetRV(void) { return g_rc.rv; } // 右纵
uint8_t ChasRC_IsOnline(void) { return g_rc.online; } // 在线标志
