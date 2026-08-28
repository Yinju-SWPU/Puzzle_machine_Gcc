/**
  ******************************************************************************
  * @file    uart_protocol.c
  * @brief   串口环形缓冲解析 + CRC16 校验 + 自动 ACK 回传
  *          (防CPU抢读超前版 + 抗噪声不复位版 + 半帧超时自愈版)
  ******************************************************************************
  */

#include "uart_protocol.h"
#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h"
#include "dma.h"
#include <string.h>

extern DMA_HandleTypeDef hdma_usart1_rx;

uint8_t  rx_dma_buf[RX_BUFFER_SIZE];
uint32_t rx_read_ptr = 0;

/* ---- 诊断用计数器：可在调试器里直接看，或者后续加到某条上报指令里 ---- */
volatile uint32_t g_uart_error_count   = 0; // HAL_UART_ErrorCallback 触发次数
volatile uint32_t g_uart_incomplete_to = 0; // 半截帧超时丢弃次数
volatile uint32_t g_uart_crc_fail      = 0; // CRC校验失败次数

/* ---- 半截帧超时保护：等一个帧的剩余字节，最多等这么久(ms) ----
 * 115200波特率下，一帧最长(3+30+4=37字节)理论传输时间约3.2ms，
 * 这里给足余量：正常网络抖动/CPU繁忙都能扛住，真丢了数据也能及时放弃重新扫描。 */
#define FRAME_WAIT_TIMEOUT_MS   50u

static uint8_t  frame_pending = 0;      // 是否正在等一个已识别帧头但还没收完的帧
static uint32_t frame_wait_start = 0;   // 开始等待的时刻(HAL_GetTick())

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

/**
  * @brief  统一的ACK/回包发送：改用DMA发送，且做忙检查，避免和puzzle_logic.c里
  *         Send_Finish_Ack_To_Pi()/Send_Homing_Done_To_Pi()用的HAL_UART_Transmit_DMA
  *         互相"撞车"导致某一路发送被HAL直接丢弃(HAL_BUSY)。
  *         同时避免旧的阻塞式HAL_UART_Transmit(...,100)在总线异常时卡住主循环
  *         最多100ms——这100ms内DMA仍在收数据，128字节的环形缓冲扛不住100ms的
  *         流量(115200波特率下100ms≈1150字节)，会被静默覆盖、造成隐性丢包。
  */
static void UART1_Send_Nonblocking(uint8_t *buf, uint16_t len) {
    // 如果上一次发送(不管是这里发的还是puzzle_logic.c发的)还没完成，
    // 就不再新起一次DMA发送，直接丢弃本次(對於ACK这种非关键回执，
    // 丢一次不影响功能——上位机该有自己的超时重发机制)。
    if (huart1.gState == HAL_UART_STATE_READY) {
        HAL_UART_Transmit_DMA(&huart1, buf, len);
    }
}

// 环形缓冲轮询 (防抢读死锁 + 半帧超时自愈版)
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
        if (rx_dma_buf[rx_read_ptr] == 0xAA) {

            if (available_data < 2) {
                break;
            }

            uint32_t nxt = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
            if (rx_dma_buf[nxt] == 0x55) {

                if (available_data < 3) {
                    // 收到帧头但长度字节还没到——这也算"等半截帧"，
                    // 开始计时，防止长度字节永远不来导致死等。
                    if (!frame_pending) {
                        frame_pending = 1;
                        frame_wait_start = HAL_GetTick();
                    } else if (HAL_GetTick() - frame_wait_start > FRAME_WAIT_TIMEOUT_MS) {
                        // 等太久了，判定这是噪声巧合出的假帧头，放弃，往后挪1字节重新扫描
                        g_uart_incomplete_to++;
                        frame_pending = 0;
                        rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                        continue;
                    }
                    break;
                }

                uint32_t len_idx = (rx_read_ptr + 2) % RX_BUFFER_SIZE;
                uint8_t len = rx_dma_buf[len_idx];

                if (len > 30) {
                    frame_pending = 0;
                    rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                    continue;
                }

                uint32_t frame_total_len = 3 + len + 4;

                if (available_data >= frame_total_len) {
                    // 帧收完了，不管之前有没有在等，都清掉pending状态
                    frame_pending = 0;

                    uint8_t frame_buf[40];
                    for (int i = 0; i < frame_total_len; i++) {
                        frame_buf[i] = rx_dma_buf[(rx_read_ptr + i) % RX_BUFFER_SIZE];
                    }

                    uint8_t expected_tail1 = frame_buf[frame_total_len - 2];
                    uint8_t expected_tail2 = frame_buf[frame_total_len - 1];

                    if (expected_tail1 == 0x0D && expected_tail2 == 0x0A) {

                        uint16_t calc_crc = Calculate_CRC16(frame_buf, 3 + len);
                        uint16_t rx_crc = frame_buf[3 + len] | (frame_buf[3 + len + 1] << 8);

                        if (calc_crc == rx_crc) {

                            // ---- 原包回传 ACK ----
                            // ⚠️ 关键修复：把 AA 改成 BB 之后，帧内容变了，
                            // 必须重新计算CRC，否则上位机一验证ACK的CRC必定失败，
                            // 表现为"每条ACK都像丢包/损坏"——这是纯软件bug，
                            // 和串口硬件质量无关，之前一直被当成物理丢包的一部分。
                            static uint8_t ack_buf[40];
                            memcpy(ack_buf, frame_buf, frame_total_len);
                            ack_buf[0] = 0xBB;
                            uint16_t ack_crc = Calculate_CRC16(ack_buf, 3 + len);
                            ack_buf[3 + len]     = ack_crc & 0xFF;
                            ack_buf[3 + len + 1] = (ack_crc >> 8) & 0xFF;

                            UART1_Send_Nonblocking(ack_buf, frame_total_len);

                            // 路由指令
                            uint8_t cmd = frame_buf[3];
                            if (cmd == CMD_START_RUN && len == 0x15) {
                                Parse_Run_Command(&frame_buf[4]);
                            }
                            else if (cmd == CMD_GO_HOME) {
                                sys_state = STATE_HOMING_START;
                            }
                        } else {
                            g_uart_crc_fail++;
                        }

                        rx_read_ptr = (rx_read_ptr + frame_total_len) % RX_BUFFER_SIZE;
                        continue;

                    } else {
                        rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                        continue;
                    }
                } else {
                    // 帧头+长度都合法，但数据还没收完——开始/继续计时等待
                    if (!frame_pending) {
                        frame_pending = 1;
                        frame_wait_start = HAL_GetTick();
                    } else if (HAL_GetTick() - frame_wait_start > FRAME_WAIT_TIMEOUT_MS) {
                        // 剩余字节迟迟不来（大概率是那批数据在链路异常时真丢了），
                        // 不能死等，放弃这个帧头，只往后挪1字节，让后面新到的
                        // 数据(哪怕是下一条正常指令)能被重新扫描到，而不是永远
                        // 卡在这个等不到的半截帧上——这就是防"环形缓冲区卡死"。
                        g_uart_incomplete_to++;
                        frame_pending = 0;
                        rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                        continue;
                    }
                    break;
                }
            } else {
                frame_pending = 0;
                rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
                continue;
            }
        } else {
            rx_read_ptr = (rx_read_ptr + 1) % RX_BUFFER_SIZE;
        }
    }
}

/**
  * @brief  串口初始化收尾：在 main.c 里 HAL_UART_Receive_DMA() 之后调用一次。
  *         关闭 PE(校验错误)/ERR(帧错误、噪声错误、溢出错误)中断的"阻塞式"
  *         响应——核心目的是：单字节噪声不再触发整个DMA接收链路复位。
  *         详细原理见聊天里之前的分析，这里不再重复。
  */
void UART_Protocol_PostInit(void) {
    __HAL_UART_DISABLE_IT(&huart1, UART_IT_PE);
    __HAL_UART_DISABLE_IT(&huart1, UART_IT_ERR);
}

/**
  * @brief  HAL 库串口硬件错误恢复回调
  * @note   关闭PE/ERR中断后，NE/FE/PE基本不会再走到这里；ORE(溢出)理论上
  *         DMA模式下极少发生，但保留兜底，且这里必须同步rx_read_ptr，
  *         否则DMA写指针归零而读指针没归零，会导致读到过期垃圾数据。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        g_uart_error_count++;

        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);

        rx_read_ptr = 0;       // 关键修复：与DMA重启后的写指针重新对齐
        frame_pending = 0;     // 链路复位了，之前"正在等的半截帧"也作废

        HAL_UART_Receive_DMA(&huart1, rx_dma_buf, RX_BUFFER_SIZE);
    }
}