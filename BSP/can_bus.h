#ifndef __CAN_BUS_H
#define __CAN_BUS_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

extern FDCAN_HandleTypeDef hfdcan1;
void MX_FDCAN1_Init(void); // 由 CubeMX 生成

/* ---------------- 发送 ---------------- */
typedef struct {
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t               TxData[8];
} CAN_Tx_t;

extern CAN_Tx_t can_tx;

void CAN_Bus_Init(void);                      // 原 board_init()
void can_SendCmd(uint8_t *cmd, uint8_t len);   // Emm_V5系列专用分包发送

/* ---------------- 接收：独立环形缓冲，和UART的rx_dma_buf完全分开 ---------------- */
#define CAN_RXBUF_SIZE  32

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  is_extended; // 0=标准帧(FDCAN_STANDARD_ID), 1=扩展帧(FDCAN_EXTENDED_ID)
    uint8_t  data[8];
} CAN_Frame_t;

typedef struct {
    CAN_Frame_t buffer[CAN_RXBUF_SIZE];
    volatile uint8_t  ptrWrite;
    volatile uint8_t  ptrRead;
    volatile uint32_t overflow_count;
} CAN_RxBuf_t;

extern CAN_RxBuf_t can_rxbuf;

void CAN_RxBuf_Process(void); // 主循环里调用，取帧+按你原来main.c里的规则分发

#endif