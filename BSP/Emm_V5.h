#ifndef __EMM_V5_H
#define __EMM_V5_H

#include "can_bus.h"
#include <stdbool.h>
#include <stdint.h>

/**********************************************************
***	Emm_V5.0 步进闭环控制例程 (HAL库移植版 + 详尽注释版)
**********************************************************/

#define		ABS(x)		((x) > 0 ? (x) : -(x))

/* 系统参数读取指令枚举 */
typedef enum {
	S_VER   = 0,			/* 读取固件版本和对应的硬件版本 */
	S_RL    = 1,			/* 读取相电阻和相电感 */
	S_PID   = 2,			/* 读取PID参数 */
	S_VBUS  = 3,			/* 读取总线电压 */
	S_CPHA  = 5,			/* 读取相电流 */
	S_ENCL  = 7,			/* 读取经过线性化校准后的编码器值 */
	S_TPOS  = 8,			/* 读取电机目标位置角度 */
	S_VEL   = 9,			/* 读取电机实时转速 */
	S_CPOS  = 10,			/* 读取电机实时位置角度 (亦可调用单独封装的 Emm_V5_Read_Realtime_Pos 函数) */
	S_PERR  = 11,			/* 读取电机位置误差角度 */
	S_FLAG  = 13,			/* 读取使能/到位/堵转状态标志位 */
	S_Conf  = 14,			/* 读取驱动参数 */
	S_State = 15,			/* 读取系统状态参数 */
	S_ORG   = 16,           /* 读取正在回零/回零失败状态标志位 */
} SysParams_t;


/**********************************************************
*** 函数原型声明与参数说明
**********************************************************/

void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr); // 将当前位置清零
void Emm_V5_Reset_Clog_Pro(uint8_t addr); // 解除堵转保护
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s); // 读取参数
void Emm_V5_Read_Realtime_Pos(uint8_t addr); // 【新增】读取电机实时位置

void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode); // 修改开/闭环模式
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF); // 电机使能控制
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF); // 速度模式
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF); // 位置模式
void Emm_V5_Stop_Now(uint8_t addr, bool snF); // 立即停止
void Emm_V5_Synchronous_motion(uint8_t addr); // 触发同步运动

void Emm_V5_Origin_Set_O(uint8_t addr, bool svF); // 设置单圈回零零点位置
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF); // 修改回零参数
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF); // 触发回零
void Emm_V5_Origin_Interrupt(uint8_t addr); // 强制中断回零

#endif