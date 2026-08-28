#include "can_bus.h"
#include "QD4310.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
extern QD4310_t Motor_4;
extern QD4310_t Motor_5;
extern volatile uint8_t emm_motor_reached[4]; // 定义在main.c

CAN_Tx_t    can_tx    = {0};
CAN_RxBuf_t can_rxbuf = {0};

const uint32_t FDCAN_DLC_Mapping[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

/* ==================== 初始化 ==================== */
static void CAN1_Filter_Config(void)
{
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE,
                                     FDCAN_FILTER_REMOTE) != HAL_OK) {
        Error_Handler();
    }
}

void CAN_Bus_Init(void)
{
    CAN1_Filter_Config();
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        Error_Handler();
    }
}

/* ==================== 发送 ==================== */
void can_SendCmd(uint8_t *cmd, uint8_t len)
{
    uint8_t i = 0, j = len - 2, k, l, packNum = 0;

    can_tx.TxHeader.IdType = FDCAN_EXTENDED_ID;
    can_tx.TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    can_tx.TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    can_tx.TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    can_tx.TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    can_tx.TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    can_tx.TxHeader.MessageMarker = 0;

    while (i < j) {
        k = j - i;
        can_tx.TxHeader.Identifier = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
        can_tx.TxData[0] = cmd[1];

        if (k < 7) {
            for (l = 0; l < k; l++, i++) can_tx.TxData[l + 1] = cmd[i + 2];
            can_tx.TxHeader.DataLength = FDCAN_DLC_Mapping[k + 1];
        } else {
            for (l = 0; l < 7; l++, i++) can_tx.TxData[l + 1] = cmd[i + 2];
            can_tx.TxHeader.DataLength = FDCAN_DLC_Mapping[8];
        }

        uint32_t wait_start = HAL_GetTick();
        while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) {
            if (HAL_GetTick() - wait_start > 10) return;
        }

        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &can_tx.TxHeader, can_tx.TxData) != HAL_OK) {
            Error_Handler();
        }
        ++packNum;
    }
}

/* ==================== 接收环形缓冲（ISR只搬运，不做业务判断） ==================== */
static bool CAN_RxBuf_Push(uint32_t id, uint8_t is_extended, uint8_t dlc, const uint8_t *data)
{
    uint8_t next = (can_rxbuf.ptrWrite + 1) % CAN_RXBUF_SIZE;
    if (next == can_rxbuf.ptrRead) {
        can_rxbuf.overflow_count++;   // 满了丢新帧，不覆盖、不阻塞ISR
        return false;
    }
    CAN_Frame_t *f = &can_rxbuf.buffer[can_rxbuf.ptrWrite];
    f->id = id;
    f->dlc = dlc;
    f->is_extended = is_extended;
    memcpy(f->data, data, 8);
    can_rxbuf.ptrWrite = next;
    return true;
}

static bool CAN_RxBuf_Pop(CAN_Frame_t *out)
{
    if (can_rxbuf.ptrRead == can_rxbuf.ptrWrite) return false;
    *out = can_rxbuf.buffer[can_rxbuf.ptrRead];
    can_rxbuf.ptrRead = (can_rxbuf.ptrRead + 1) % CAN_RXBUF_SIZE;
    return true;
}

/* 主循环里调用：分发逻辑和你原来main.c里那份HAL_FDCAN_RxFifo0Callback完全一致，
   只是从ISR上下文挪到了主循环上下文，ISR现在只负责快速搬运。 */
void CAN_RxBuf_Process(void)
{
    CAN_Frame_t f;
    while (CAN_RxBuf_Pop(&f)) {
        if (!f.is_extended) {
            // QD4310 伺服电机反馈 (标准帧 0x500段)
            if (f.id >= 0x500 && f.id <= 0x508) {
                uint8_t rx_id = f.id & 0xFF;
                if (rx_id == Motor_4.id)      QD4310_Update(&Motor_4, f.data);
                else if (rx_id == Motor_5.id) QD4310_Update(&Motor_5, f.data);
            }
        } else {
            // 张大头步进电机反馈 (扩展帧)
            uint8_t motor_id  = (f.id >> 8) & 0xFF;
            uint8_t func_code = f.data[0];
            if (func_code == 0x3A && motor_id <= 3) {
                emm_motor_reached[motor_id] = (f.data[1] & 0x02) ? 1 : 0;
            }
        }
    }
}

/* ==================== ISR回调（全项目唯一一份） ==================== */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) {
        FDCAN_RxHeaderTypeDef rxHeader;
        uint8_t rxData[8];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxHeader, rxData) == HAL_OK) {
            CAN_RxBuf_Push(rxHeader.Identifier,
                           (rxHeader.IdType == FDCAN_EXTENDED_ID) ? 1 : 0,
                           8, rxData);
        }
        // 注意：FDCAN的RX_FIFO0_NEW_MESSAGE通知是"电平式"持续使能的，
        // 不用像某些UART事件那样每次都重新Activate，这里不再调用
        // HAL_FDCAN_ActivateNotification——原main.c里那份也没调，是对的。
    }
}