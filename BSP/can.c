#include "can.h"

extern FDCAN_HandleTypeDef hfdcan1;
CAN_t can = {0};

/* FDCAN DLC 映射表：解决传统 CAN 的 0~8 数值与 FDCAN 宏定义的转换 */
const uint32_t FDCAN_DLC_Mapping[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

/**
  * @brief  CAN 发送指令 (FDCAN 扩展帧分包逻辑)
  */
void can_SendCmd(uint8_t *cmd, uint8_t len)
{
    uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;
    j = len - 2;

    // 清零发送结构体参数
    can.TxHeader.IdType = FDCAN_EXTENDED_ID;
    can.TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    can.TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    can.TxHeader.BitRateSwitch = FDCAN_BRS_OFF;       // 不使用波特率切换
    can.TxHeader.FDFormat = FDCAN_CLASSIC_CAN;        // 强制使用经典 CAN 格式 (兼容现有电机)
    can.TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    can.TxHeader.MessageMarker = 0;

    while(i < j)
    {
        k = j - i;

        // 拼接扩展 ID: (地址 << 8) | 包序号
        can.TxHeader.Identifier = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;

        can.TxData[0] = cmd[1]; // Data[0] 固定为功能码

        if(k < 7)
        {
            for(l = 0; l < k; l++, i++) { can.TxData[l + 1] = cmd[i + 2]; }
            can.TxHeader.DataLength = FDCAN_DLC_Mapping[k + 1]; // 使用映射表获取 DLC
        }
        else
        {
            for(l = 0; l < 7; l++, i++) { can.TxData[l + 1] = cmd[i + 2]; }
            can.TxHeader.DataLength = FDCAN_DLC_Mapping[8];
        }

        // 等待 FDCAN 发送 FIFO 有空余位置
        while(HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0);

        // 压入发送队列 (FDCAN 专有 API)
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &can.TxHeader, can.TxData) != HAL_OK)
        {
            Error_Handler();
        }

        ++packNum;
    }
}