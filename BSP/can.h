#ifndef __CAN_H
#define __CAN_H

#include "main.h"
#include <stdbool.h>

extern FDCAN_HandleTypeDef hfdcan1;
void MX_FDCAN1_Init(void); // 由 CubeMX 生成

typedef struct {
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t               RxData[8];
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t               TxData[8];
    volatile bool         rxFrameFlag;
} CAN_t;

extern CAN_t can;

void can_SendCmd(uint8_t *cmd, uint8_t len);

#endif