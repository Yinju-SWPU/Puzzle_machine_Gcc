#ifndef __PUZZLE_LOGIC_H
#define __PUZZLE_LOGIC_H

#include "main.h"

// 拼图机状态机节点定义
typedef enum {
    STATE_IDLE = 0,
    
    // 阶段1：移动到当前拼图位置并抓取
    STATE_MOVE_TO_CURR,
    STATE_WAIT_CURR_ARRIVE,
    STATE_Z_DOWN_CATCH,
    STATE_WAIT_Z_DOWN_CATCH,
    STATE_Z_UP_CATCH,
    STATE_WAIT_Z_UP_CATCH,
    
    // 阶段2：旋转角度 + 移动到目标位置并放置
    STATE_ROTATE_TO_TARGET,
    STATE_WAIT_ROTATE_ARRIVE,
    STATE_MOVE_TO_TARGET,
    STATE_WAIT_TARGET_ARRIVE,
    STATE_Z_DOWN_RELEASE,
    STATE_WAIT_Z_DOWN_RELEASE,
    STATE_Z_UP_RELEASE,
    STATE_WAIT_Z_UP_RELEASE,
    
    // 阶段3：回零流程
    STATE_HOMING_START,
    STATE_HOMING_WAIT_XY,
    STATE_HOMING_BACKOFF,       // 新增：撞开关后退让，脱离限位开关触发状态
    STATE_HOMING_BACKOFF_WAIT,  // 新增：等待退让到位或开关释放
    STATE_HOMING_Z_DOWN,
    STATE_HOMING_Z_UP,

    // 异常/报警状态
    STATE_FAULT_TIMEOUT         // 新增：Z轴回零超时等异常情况的报警停机状态
} PuzzleState_t;

// 跨文件共享的状态与坐标变量声明
extern PuzzleState_t sys_state;
extern float cur_x, cur_y, cur_theta, tgt_x, tgt_y;

// 函数声明
void Puzzle_Task_Run(void);
void Send_Finish_Ack_To_Pi(void);
void Send_Homing_Done_To_Pi(void);

#endif