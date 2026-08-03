#include "board.h"
#include "can.h" // 确保这里包含了 FDCAN 相关的 main.h

/* 引用外部 FDCAN 句柄，注意 G431 是 hfdcan1 */
extern FDCAN_HandleTypeDef hfdcan1;

/**
  * @brief  配置 FDCAN 过滤器（接收所有消息，混合标准帧与扩展帧）
  */
static void CAN1_Filter_Config(void)
{
    /* FDCAN 中，可以通过全局过滤器直接接收所有标准帧和扩展帧到 RX FIFO0 */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_ACCEPT_IN_RX_FIFO0, // 标准帧放行到 FIFO0
                                     FDCAN_ACCEPT_IN_RX_FIFO0, // 扩展帧放行到 FIFO0
                                     FDCAN_FILTER_REMOTE,      // 处理遥控帧
                                     FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
  * @brief  板级初始化封装
  */
void board_init(void)
{
    /* 1. 配置过滤器 */
    CAN1_Filter_Config();

    /* 2. 启动 FDCAN 外设 */
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

    /* 3. 使能接收中断通知 (RX FIFO0 新消息中断) */
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}