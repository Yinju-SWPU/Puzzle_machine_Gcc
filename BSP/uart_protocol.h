#ifndef __UART_PROTOCOL_H
#define __UART_PROTOCOL_H

#include "main.h"

#define RX_BUFFER_SIZE 128
extern uint8_t rx_dma_buf[RX_BUFFER_SIZE];

// 函数声明
void UART_RingBuf_Poll(void);
uint16_t Calculate_CRC16(uint8_t *data, uint32_t len); // 新增 CRC16 暴露接口

void UART_Protocol_PostInit(void);
extern volatile uint32_t g_uart_error_count;
extern volatile uint32_t g_uart_incomplete_to;
extern volatile uint32_t g_uart_crc_fail;

#endif