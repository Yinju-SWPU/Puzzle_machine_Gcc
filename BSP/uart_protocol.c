/**
  ******************************************************************************
  * @file    uart_protocol.c
  * @brief   串口环形缓冲解析 + CRC16 校验 + 自动 ACK 回传 (防 CPU 抢读超前版)
  ******************************************************************************
  */

#include "uart_protocol.h"
#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart1_rx;

uint8_t rx_dma_buf[RX_BUFFER_SIZE];
uint32_t rx_read_ptr = 0;

/**
  * @brief  标准 Modbus CRC16 计算函数
  */
uint16_t Calculate_CRC16(uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFF;
    for (uint32_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)data[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// 解析载荷数据
static void Parse_Run_Command(uint8_t* payload) {
    memcpy(&cur_x, payload + 0,  4);
    memcpy(&cur_y, payload + 4,  4);
    memcpy(&cur_theta, payload + 8,  4);
    memcpy(&tgt_x, payload + 12, 4);
    memcpy(&tgt_y, payload + 16, 4);

    sys_state = STATE_MOVE_TO_CURR;
}

// 环形缓冲轮询 (防抢读死锁版)
void UART_RingBuf_Poll(void)
{
    // 获取此时此刻 DMA 硬件真正的写指针
    uint32_t write_ptr = RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);

    while (rx_read_ptr != write_ptr) {

        // 1. 计算当前缓冲区里【有效数据的总字节数】
        uint32_t available_data = (write_ptr >= rx_read_ptr) ?
                                  (write_ptr - rx_read_ptr) :
                                  (RX_BUFFER_SIZE - rx_read_ptr + write_ptr);

        // ================== 严格的安全拦截屏障 ==================
        // 找帧头第一字节
        if (rx_dma_buf[rx_read_ptr] == 0xAA) {

            // 【保护1】：如果要查第2个字节(0x55)，前提是必须已经收到了至少2个字节！
            if (available_data < 2) {
                break; // 暂不处理，等待 DMA 下一次搬运
            }

            uint32_t nxt = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
            if (rx_dma_buf[nxt] == 0x55) {

                // 【保护2】：如果要查第3个字节(长度)，必须已经收到了至少3个字节！
                if (available_data < 3) {
                    break;
                }

                uint32_t len_idx = (rx_read_ptr + 2) % RX_BUFFER_SIZE;
                uint8_t len = rx_dma_buf[len_idx];

                // 防死锁：如果收到的是电磁噪声导致的乱码长度，直接跳过
                if (len > 30) {
                    rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                    continue;
                }

                // 计算这一整帧应该有多长
                uint32_t frame_total_len = 3 + len + 4;

                // 【保护3】：只有收齐了一整帧的所有字节，才开始提数据
                if (available_data >= frame_total_len) {

                    // 将环形数据提取到线性数组中处理
                    uint8_t frame_buf[40];
                    for (int i = 0; i < frame_total_len; i++) {
                        frame_buf[i] = rx_dma_buf[(rx_read_ptr + i) % RX_BUFFER_SIZE];
                    }

                    uint8_t expected_tail1 = frame_buf[frame_total_len - 2];
                    uint8_t expected_tail2 = frame_buf[frame_total_len - 1];

                    // 校验帧尾
                    if (expected_tail1 == 0x0D && expected_tail2 == 0x0A) {

                        // 校验 CRC
                        uint16_t calc_crc = Calculate_CRC16(frame_buf, 3 + len);
                        uint16_t rx_crc = frame_buf[3 + len] | (frame_buf[3 + len + 1] << 8);

                        if (calc_crc == rx_crc) {

                            // 原包回传 ACK (把 AA 改成 BB)
                            uint8_t ack_buf[40];
                            memcpy(ack_buf, frame_buf, frame_total_len);
                            ack_buf[0] = 0xBB;
                            HAL_UART_Transmit(&huart1, ack_buf, frame_total_len, 100);

                            // 路由指令
                            uint8_t cmd = frame_buf[3];
                            if (cmd == CMD_START_RUN && len == 0x15) {
                                Parse_Run_Command(&frame_buf[4]);
                            }
                            else if (cmd == CMD_GO_HOME) {
                                sys_state = STATE_HOMING_START;
                            }
                        }

                        // 无论CRC对不对，只要帧尾正确，这批数据就处理完丢弃
                        rx_read_ptr = (rx_read_ptr + frame_total_len) % RX_BUFFER_SIZE;
                        continue;

                    } else {
                        // 尾巴不对，说明 AA 55 是巧合的乱码，只往后推一个字节
                        rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                        continue;
                    }
                } else {
                    // 数据合法，但这一帧还没收完，跳出等待
                    break;
                }
            } else {
                // 第 2 个字节不是 0x55，说明当前 0xAA 是垃圾数据
                rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                continue;
            }
        } else {
            // 当前字节连 0xAA 都不是，直接丢弃
            rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
        }
    }
}

/**
  * @brief  HAL 库串口硬件错误恢复回调
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // 清除溢出、帧错误等硬件标志位
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);

        // 重新启动 DMA
        HAL_UART_Receive_DMA(&huart1, rx_dma_buf, RX_BUFFER_SIZE);
    }
}