#ifndef __FIFO_H
#define __FIFO_H

/* 针对 STM32G4 系列 HAL 库的头文件 */
#include "main.h"
#include <stdbool.h>
#include <string.h>
#include <string.h>

/**********************************************************
***	Emm_V5.0步进闭环控制例程移植版 (HAL库)
**********************************************************/

#define 	FIFO_SIZE   128

typedef struct {
	uint16_t buffer[FIFO_SIZE];
	__IO uint8_t ptrWrite; // 写指针
	__IO uint8_t ptrRead;  // 读指针
} FIFO_t;

/* 外部声明 */
extern __IO FIFO_t rxFIFO;

/* 函数声明 */
void fifo_initQueue(void);
void fifo_enQueue(uint16_t data);
uint16_t fifo_deQueue(void);
bool fifo_isEmpty(void);
uint16_t fifo_queueLength(void);

#endif
