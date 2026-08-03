#include "Emm_V5.h"

/**********************************************************
***	Emm_V5.0 步进闭环控制例程 (HAL库移植版 + 详尽注释版)
**********************************************************/

/**
  * @brief    将当前位置清零
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;                       // 地址
  cmd[1] = 0x0A;                       // 功能码
  cmd[2] = 0x6D;                       // 辅助码
  cmd[3] = 0x6B;                       // 校验字节
  can_SendCmd(cmd, 4);
}

/**
  * @brief    解除堵转保护
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  */
void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x0E;
  cmd[2] = 0x52;
  cmd[3] = 0x6B;
  can_SendCmd(cmd, 4);
}

/**
  * @brief    读取系统参数 (通过枚举传入需要读取的项)
  * @param    addr: 电机地址
  * @param    s: 系统参数类型枚举 (如 S_VBUS, S_VEL 等)
  */
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
  uint8_t i = 0;
  uint8_t cmd[16] = {0};

  cmd[i] = addr; ++i;

  switch(s)
  {
    case S_VER  : cmd[i] = 0x1F; ++i; break;
    case S_RL   : cmd[i] = 0x20; ++i; break;
    case S_PID  : cmd[i] = 0x21; ++i; break;
    case S_VBUS : cmd[i] = 0x24; ++i; break;
    case S_CPHA : cmd[i] = 0x27; ++i; break;
    case S_ENCL : cmd[i] = 0x31; ++i; break;
    case S_TPOS : cmd[i] = 0x33; ++i; break;
    case S_VEL  : cmd[i] = 0x35; ++i; break;
    case S_CPOS : cmd[i] = 0x36; ++i; break;
    case S_PERR : cmd[i] = 0x37; ++i; break;
    case S_FLAG : cmd[i] = 0x3A; ++i; break;
    case S_ORG  : cmd[i] = 0x3B; ++i; break;
    case S_Conf : cmd[i] = 0x42; ++i; cmd[i] = 0x6C; ++i; break;
    case S_State: cmd[i] = 0x43; ++i; cmd[i] = 0x7A; ++i; break;
    default: break;
  }

  cmd[i] = 0x6B; ++i;
  can_SendCmd(cmd, i);
}

/**
  * @brief    【新增指令】读取电机实时位置
  * @param    addr: 电机地址 (1-255，读取指令不要使用0广播地址)
  * @note     发送后，电机将返回 0x36 功能码所在的帧，需要在 CAN 接收中断里解析。
  */
void Emm_V5_Read_Realtime_Pos(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x36;
  cmd[2] = 0x6B;
  can_SendCmd(cmd, 3);
}

/**
  * @brief    修改开环/闭环控制模式
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  * @param    svF:  是否存储标志 (0: 不存储断电丢失, 1: 存储到 Flash)
  * @param    ctrl_mode: 控制模式 (1: PUL_OPEN 开环模式, 2: PUL_FOC 闭环模式)
  */
void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x46;
  cmd[2] = 0x69;
  cmd[3] = (uint8_t)svF;
  cmd[4] = ctrl_mode;
  cmd[5] = 0x6B;
  can_SendCmd(cmd, 6);
}

/**
  * @brief    使能信号控制
  * @param    addr:  电机地址 (1-255, 0为广播地址)
  * @param    state: 使能状态 (0: 取消使能, 1: 使能电机)
  * @param    snF:   多机同步标志 (0: 不启用多机同步/立即执行, 1: 启用多机同步)
  */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0xF3;
  cmd[2] = 0xAB;
  cmd[3] = (uint8_t)state;
  cmd[4] = (uint8_t)snF;
  cmd[5] = 0x6B;
  can_SendCmd(cmd, 6);
}

/**
  * @brief    速度模式控制
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  * @param    dir:  旋转方向 (0: CW 顺时针, 1: CCW 逆时针)
  * @param    vel:  目标转速 (单位: RPM，即转/分钟)
  * @param    acc:  加速度档位 (0-255 档位，0为不使用加减速曲线直接启动)
  * @param    snF:  多机同步标志 (0: 立即执行, 1: 启用多机同步，需等待同步指令)
  */
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0xF6;
  cmd[2] = dir;
  cmd[3] = (uint8_t)(vel >> 8);
  cmd[4] = (uint8_t)(vel >> 0);
  cmd[5] = acc;
  cmd[6] = (uint8_t)snF;
  cmd[7] = 0x6B;
  can_SendCmd(cmd, 8);
}

/**
  * @brief    位置模式控制
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  * @param    dir:  旋转方向 (0: CW 顺时针, 1: CCW 逆时针)
  * @param    vel:  目标转速 (单位: RPM)
  * @param    acc:  加速度档位 (0-255 档位)
  * @param    clk:  发送的脉冲数 (电机转动的距离，受驱动器细分影响，例如16细分下3200个脉冲为一圈)
  * @param    raF:  相对/绝对模式标志 (0: 相对位置模式, 1: 绝对位置模式)
  * @param    snF:  多机同步标志 (0: 立即执行, 1: 启用多机同步)
  */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF)
{
  uint8_t cmd[16] = {0};
  cmd[0]  = addr;
  cmd[1]  = 0xFD;
  cmd[2]  = dir;
  cmd[3]  = (uint8_t)(vel >> 8);
  cmd[4]  = (uint8_t)(vel >> 0);
  cmd[5]  = acc;
  cmd[6]  = (uint8_t)(clk >> 24);
  cmd[7]  = (uint8_t)(clk >> 16);
  cmd[8]  = (uint8_t)(clk >> 8);
  cmd[9]  = (uint8_t)(clk >> 0);
  cmd[10] = (uint8_t)raF;
  cmd[11] = (uint8_t)snF;
  cmd[12] = 0x6B;
  can_SendCmd(cmd, 13);
}

/**
  * @brief    立即停止 (紧急刹车)
  * @param    addr: 电机地址 (1-255, 0为广播地址)
  * @param    snF:  多机同步标志 (0: 立即执行, 1: 启用多机同步)
  */
void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0xFE;
  cmd[2] = 0x98;
  cmd[3] = (uint8_t)snF;
  cmd[4] = 0x6B;
  can_SendCmd(cmd, 5);
}

/**
  * @brief    触发多机同步运动
  * @param    addr: 电机地址 (通常使用 0x00 广播地址触发总线上所有处于等待同步的电机)
  */
void Emm_V5_Synchronous_motion(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0xFF;
  cmd[2] = 0x66;
  cmd[3] = 0x6B;
  can_SendCmd(cmd, 4);
}

/**
  * @brief    设置单圈回零的零点位置
  * @param    addr: 电机地址
  * @param    svF:  是否存储标志 (0: 不存储, 1: 存储)
  */
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x93;
  cmd[2] = 0x88;
  cmd[3] = (uint8_t)svF;
  cmd[4] = 0x6B;
  can_SendCmd(cmd, 5);
}

/**
  * @brief    修改回零参数
  * @param    addr:   电机地址
  * @param    svF:    是否存储标志 (0: 不存储, 1: 存储)
  * @param    o_mode: 回零模式 (0: 单圈就近, 1: 单圈方向, 2: 多圈无限位碰撞回零, 3: 多圈有限位开关回零)
  * @param    o_dir:  回零方向 (0: CW 顺时针, 1: CCW 逆时针)
  * @param    o_vel:  回零速度 (单位: RPM)
  * @param    o_tm:   回零超时时间 (单位: ms)
  * @param    sl_vel: 无限位碰撞回零检测转速 (单位: RPM)
  * @param    sl_ma:  无限位碰撞回零检测电流 (单位: mA)
  * @param    sl_ms:  无限位碰撞回零检测时间 (单位: ms)
  * @param    potF:   上电自动触发回零功能标志 (0: 禁用, 1: 使能)
  */
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF)
{
  uint8_t cmd[32] = {0};
  cmd[0] = addr;
  cmd[1] = 0x4C;
  cmd[2] = 0xAE;
  cmd[3] = (uint8_t)svF;
  cmd[4] = o_mode;
  cmd[5] = o_dir;
  cmd[6] = (uint8_t)(o_vel >> 8);
  cmd[7] = (uint8_t)(o_vel >> 0);
  cmd[8] = (uint8_t)(o_tm >> 24);
  cmd[9] = (uint8_t)(o_tm >> 16);
  cmd[10]= (uint8_t)(o_tm >> 8);
  cmd[11]= (uint8_t)(o_tm >> 0);
  cmd[12]= (uint8_t)(sl_vel >> 8);
  cmd[13]= (uint8_t)(sl_vel >> 0);
  cmd[14]= (uint8_t)(sl_ma >> 8);
  cmd[15]= (uint8_t)(sl_ma >> 0);
  cmd[16]= (uint8_t)(sl_ms >> 8);
  cmd[17]= (uint8_t)(sl_ms >> 0);
  cmd[18]= (uint8_t)potF;
  cmd[19]= 0x6B;
  can_SendCmd(cmd, 20);
}

/**
  * @brief    触发回零
  * @param    addr:   电机地址
  * @param    o_mode: 触发的回零模式 (0: 单圈就近, 1: 单圈方向, 2: 多圈无限位, 3: 多圈有限位)
  * @param    snF:    多机同步标志 (0: 立即执行, 1: 启用多机同步)
  */
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x9A;
  cmd[2] = o_mode;
  cmd[3] = (uint8_t)snF;
  cmd[4] = 0x6B;
  can_SendCmd(cmd, 5);
}

/**
  * @brief    强制中断并退出回零操作
  * @param    addr: 电机地址
  */
void Emm_V5_Origin_Interrupt(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  cmd[0] = addr;
  cmd[1] = 0x9C;
  cmd[2] = 0x48;
  cmd[3] = 0x6B;
  can_SendCmd(cmd, 4);
}