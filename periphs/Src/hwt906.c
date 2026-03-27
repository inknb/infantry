#include "hwt906.h"
#include "usart.h"
#include "rm_referee.h"

// 协议常量
#define FRAME_HEADER_1    0x5A
#define FRAME_HEADER_2    0xA5
#define IMUSOL_PACKET_TAG 0x91
#define IMUSOL_PACKET_SIZE 76   // 0x91数据包长度（不含帧头）
#define RX_BUFFER_SIZE    256    // DMA缓冲区大小

extern UART_HandleTypeDef huart1;  // 假设使用USART1
extern DMA_HandleTypeDef hdma_usart1_rx;

Gyro gyro = {0};                   // 全局姿态数据
uint8_t rx_buffer[RX_BUFFER_SIZE];  // DMA接收缓冲区


/**
 * @brief 初始化陀螺仪
 */
void hwt906_init(void)
{
    // 初始化结构体
    gyro.roll = 0.0f;
    gyro.pitch = 0.0f;
    gyro.yaw = 0.0f;
    gyro.roll_rate = 0.0f;
    gyro.pitch_rate = 0.0f;
    gyro.yaw_rate = 0.0f;

    // 启用带IDLE中断的DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer, RX_BUFFER_SIZE);
    // 禁用半传输中断，减少中断次数
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}


/*------------------------------ CRC校验函数 ------------------------------*/
// 与手册完全一致的CRC16实现
static void crc16_update(uint16_t *currentCrc, const uint8_t *src, uint32_t lengthInBytes) {
    uint32_t crc = *currentCrc;
    for (uint32_t j = 0; j < lengthInBytes; ++j) {
        crc ^= (uint16_t)(src[j] << 8);
        for (uint32_t i = 0; i < 8; ++i) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    *currentCrc = crc & 0xFFFF;
}

/*---------------------------- 数据解析函数 ----------------------------*/
void ParseGyroData(uint8_t* data, uint16_t size) {
    for (uint16_t i = 0; i < size - 1; i++) {
        // 1. 搜索帧头 0x5A 0xA5
        if (data[i] == FRAME_HEADER_1 && data[i+1] == FRAME_HEADER_2) {
            // 2. 提取帧长度和CRC
            uint16_t payload_len = data[i+2] | (data[i+3] << 8);
            uint16_t frame_crc = data[i+4] | (data[i+5] << 8);
            
            // 3. 检查数据完整性
            if (i + 6 + payload_len > size) break; // 数据不完整
            
            // 4. 计算CRC校验
            uint16_t crc = 0;
            crc16_update(&crc, &data[i], 4);          // 帧头+长度
            crc16_update(&crc, &data[i+6], payload_len); // 数据域
            if (crc != frame_crc) continue;           // CRC校验失败
            
            // 5. 解析0x91数据包
            if (data[i+6] == IMUSOL_PACKET_TAG) {
                uint8_t* payload = &data[i+6];
                float tmp_float;
                uint8_t tmp_bytes[4];
                
                /*---------- 内存对齐安全解析 ----------*/
                // 欧拉角（偏移48字节）
                memcpy(tmp_bytes, payload + 48, 4);
                memcpy(&gyro.roll, tmp_bytes, 4);     // Roll
                memcpy(tmp_bytes, payload + 52, 4);
                memcpy(&gyro.pitch, tmp_bytes, 4);    // Pitch
                memcpy(tmp_bytes, payload + 56, 4);
                memcpy(&gyro.yaw, tmp_bytes, 4);       // Yaw
                
                // 角速度（偏移24字节）
                memcpy(tmp_bytes, payload + 24, 4);
                memcpy(&gyro.roll_rate, tmp_bytes, 4); // X轴->roll_rate
                memcpy(tmp_bytes, payload + 28, 4);
                memcpy(&gyro.pitch_rate, tmp_bytes, 4);// Y轴->pitch_rate
                memcpy(tmp_bytes, payload + 32, 4);
                memcpy(&gyro.yaw_rate, tmp_bytes, 4);  // Z轴->yaw_rate
            }
            i += 5 + payload_len; // 跳过已处理数据
        }
    }
}

/**
 * @brief 串口接收完成回调函数
 * @param huart 串口句柄
 * @param Size 接收到的数据大小
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART1)
    {
       ParseGyroData(rx_buffer, Size);  // 解析数据
        // 重启DMA接收（循环模式）
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer, RX_BUFFER_SIZE);
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT); // 关闭半传输中断
    }
    else if (huart->Instance == USART6)
    {
        Referee_RX_Handle(Referee_Get_Buffer(), Size);
    }
}