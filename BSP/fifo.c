#include "fifo.h"

// 定义并初始化
__IO FIFO_t rxFIFO = {0};

/**
  * @brief  初始化队列
  */
void fifo_initQueue(void)
{
	rxFIFO.ptrRead  = 0;
	rxFIFO.ptrWrite = 0;
}

/**
  * @brief  入队
  * @param  data: 要存入的数据
  */
void fifo_enQueue(uint16_t data)
{
	uint8_t nextWrite = (rxFIFO.ptrWrite + 1) % FIFO_SIZE;
	
	// 检查是否存满，如果存满则不写入（防止覆盖未读取的数据）
	if (nextWrite != rxFIFO.ptrRead)
	{
		rxFIFO.buffer[rxFIFO.ptrWrite] = data;
		rxFIFO.ptrWrite = nextWrite;
	}
}

/**
  * @brief  出队
  * @retval 返回读出的数据
  */
uint16_t fifo_deQueue(void)
{
	uint16_t element = 0;

	if (fifo_isEmpty()) return 0; // 队列为空则返回0

	element = rxFIFO.buffer[rxFIFO.ptrRead];
	rxFIFO.ptrRead = (rxFIFO.ptrRead + 1) % FIFO_SIZE;

	return element;
}

/**
  * @brief  判断队列是否为空
  */
bool fifo_isEmpty(void)
{
	return (rxFIFO.ptrRead == rxFIFO.ptrWrite);
}

/**
  * @brief  计算队列当前长度
  */
uint16_t fifo_queueLength(void)
{
	return (rxFIFO.ptrWrite - rxFIFO.ptrRead + FIFO_SIZE) % FIFO_SIZE;
}
