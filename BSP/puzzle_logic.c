/**
  ******************************************************************************
  * @file    puzzle_logic.c
  * @brief   拼图装置非阻塞多轴协同控制状态机
  *          (加入双机反转、CAN通讯安全延时、回零退让、Z轴回零超时保护)
  ******************************************************************************
  */

#include "puzzle_logic.h"
#include "puzzle_config.h"
#include "usart.h"
#include "gpio.h"
#include "QD4310.h"
#include "Emm_V5.h"
#include <math.h>
#include "uart_protocol.h"

/* ---------------------------------------------------------------------------
 * 所有动作等待延时(XY移动余量、Z轴磁吸/抬升延时、旋转到位延时、回零退让/超时等)
 * 统一在 puzzle_config.h 第6节集中管理，本文件不再重复定义或提供兜底默认值——
 * 如果编译报错说某个 XXX_MS/XXX_MM 宏未定义，去 puzzle_config.h 里补上即可。
 * ------------------------------------------------------------------------- */

// --- 全局变量定义 ---
PuzzleState_t sys_state = STATE_HOMING_START;
static uint32_t state_tick = 0;

// 新增：记录是否为上电后或回零后的第一条运动指令
static uint8_t first_run_flag = 1;

// 上位机下发的逻辑坐标
float cur_x = 0, cur_y = 0, cur_theta = 0;
float tgt_x = 0, tgt_y = 0;

// 单片机内部记录的电机当前物理坐标
// 注：不再需要 motor_pos_theta 了——旋转轴现在直接按QD4310原生的"相对步进"
// 语义使用，不再维护一个软件侧的绝对角度状态，见 STATE_ROTATE_TO_TARGET。
static float motor_pos_x = 0, motor_pos_y = 0;

// 本次 XY 移动预计需要等待的时间(ms)，取代原来依赖CAN读位置反馈的到位判断
static uint32_t xy_wait_ms = 0;

// 蜂鸣器状态：非阻塞实现，靠 Buzzer_Update() 在每次主循环里检查是否该关掉
static uint8_t buzzer_active = 0;
static uint32_t buzzer_off_tick = 0;

/**
  * @brief  触发一次蜂鸣器提示音(非阻塞)，实际关闭动作交给 Buzzer_Update() 在
  *         每次 Puzzle_Task_Run() 开头轮询处理，不会用 HAL_Delay 卡住主循环。
  */
static void Buzzer_Beep(void) {
    BUZZER_ON();
    buzzer_off_tick = HAL_GetTick() + BUZZER_BEEP_MS;
    buzzer_active = 1;
}

/**
  * @brief  蜂鸣器到时关闭，需要每次主循环都调用一次
  */
static void Buzzer_Update(void) {
    if (buzzer_active && (HAL_GetTick() >= buzzer_off_tick)) {
        BUZZER_OFF();
        buzzer_active = 0;
    }
}

// 引入外部电机句柄及到位标志位数组
extern QD4310_t Motor_4;
extern QD4310_t Motor_5;
extern volatile uint8_t emm_motor_reached[4];

/**
  * @brief  向树莓派发送单次拼图任务完成的应答包
  */
void Send_Finish_Ack_To_Pi(void) {
    // 1. 加入 static 防止栈内存被销毁；长度由 7 扩展到 8 (容纳双字节 CRC)
    // 结构：AA 55 Len Cmd CRC_L CRC_H 0D 0A
    static uint8_t tx_buf[8] = {0xAA, 0x55, 0x01, CMD_FINISH_ACK, 0x00, 0x00, 0x0D, 0x0A};

    // 2. 动态计算 CRC16。校验范围：AA 55 01 07 (前 4 个字节)
    uint16_t crc = Calculate_CRC16(tx_buf, 4);

    // 3. 填入 CRC (小端模式)
    tx_buf[4] = crc & 0xFF;         // 低字节
    tx_buf[5] = (crc >> 8) & 0xFF;  // 高字节

    // 4. DMA 发送
    HAL_UART_Transmit_DMA(&huart1, tx_buf, 8);
}

/**
  * @brief  向树莓派发送回零完成的应答包
  * @note   数据结构和 Send_Finish_Ack_To_Pi() 完全一样，只是命令控制字换成
  *         CMD_HOMING_DONE(0x09)。结构：AA 55 01 09 CRC_L CRC_H 0D 0A
  */
void Send_Homing_Done_To_Pi(void) {
    static uint8_t tx_buf[8] = {0xAA, 0x55, 0x01, CMD_HOMING_DONE, 0x00, 0x00, 0x0D, 0x0A};

    uint16_t crc = Calculate_CRC16(tx_buf, 4);

    tx_buf[4] = crc & 0xFF;
    tx_buf[5] = (crc >> 8) & 0xFF;

    HAL_UART_Transmit_DMA(&huart1, tx_buf, 8);
}

/**
  * @brief  将数值限制在 [min_v, max_v] 区间内
  */
static float Clamp_Float(float value, float min_v, float max_v) {
    if (value < min_v) return min_v;
    if (value > max_v) return max_v;
    return value;
}

/**
  * @brief  按移动距离和电机转速，估算这一段行程大致需要多久(ms)
  * @note   distance_mm: 需要走的距离(绝对值，正负号不影响结果)
  *         speed_rpm:   该轴运行速度(RPM)
  *         换算：圈数 = 距离 / 皮带轮周长；耗时(分钟) = 圈数 / 转速(RPM)
  *         这里只是匀速理论值，不包含加减速斜坡耗时，所以调用方要在此基础上
  *         再加 XY_MOVE_TIME_MARGIN_MS 做安全余量。
  */
static uint32_t Calc_Axis_Travel_Ms(float distance_mm, uint16_t speed_rpm) {
    if (speed_rpm == 0) {
        return 0;
    }
    float revolutions = fabsf(distance_mm) / (PULLEY_DIAMETER * PI_CONST);
    float minutes = revolutions / (float)speed_rpm;
    return (uint32_t)(minutes * 60000.0f);
}

/**
  * @brief  【绝对位置模式】控制 X/Y 移动到指定平面坐标 —— 内部核心实现，不做限位
  * @note   仅供本文件内部调用：正常业务指令走下面带限位的 Move_XY_NonBlocking()；
  *         回零退让(STATE_HOMING_BACKOFF)需要移动到 0 以外的负坐标才能脱离
  *         KEY_XL/KEY_YL 开关，这个动作要绕开软件限位，所以单独抽出此函数。
  *
  * @attention 电机与软件轴的映射关系（为了和上位机的XY坐标系对齐，已互换）：
  *            - 逻辑 X 轴（dest_x、X_AXIS_SPEED、X_AXIS_MAX_MM）现在驱动 3 号电机
  *              （即原来代码里的"Y轴电机"，物理位置完全没动，只是软件里改叫X了）
  *            - 逻辑 Y 轴（dest_y、Y_AXIS_SPEED、Y_AXIS_MAX_MM）现在驱动 1/2 号电机
  *              （即原来代码里的"X轴电机"，1号为主轴、2号为反向镜像副轴）
  *            对应的限位开关也同步互换了语义，见下面 STATE_HOMING_WAIT_XY 里的说明。
  */
static void Move_XY_Core(float dest_x, float dest_y) {
    // dest_y 现在驱动 1/2 号电机（原来的"X轴电机"）
    uint8_t dir_y_main = (dest_y < 0) ? 1 : 0;
    // 2号是1号的机械反转副轴：永远与主轴方向相反
    uint8_t dir_y_mirror = (dir_y_main == 0) ? 1 : 0;

    // dest_x 现在驱动 3 号电机（原来的"Y轴电机"）
    uint8_t dir_x_main = (dest_x < 0) ? 1 : 0;

    uint32_t abs_pulses_y = (uint32_t)(fabs(dest_y) * PULSES_PER_MM); // 给1/2号电机用
    uint32_t abs_pulses_x = (uint32_t)(fabs(dest_x) * PULSES_PER_MM); // 给3号电机用

    // 在覆盖 motor_pos_x/y 之前，先按本次实际要走的距离估算所需等待时间，
    // 取 X、Y 两轴里耗时更长的一个，再加安全余量，供调用方(状态机)据此延时等待。
    uint32_t t_x = Calc_Axis_Travel_Ms(dest_x - motor_pos_x, X_AXIS_SPEED);
    uint32_t t_y = Calc_Axis_Travel_Ms(dest_y - motor_pos_y, Y_AXIS_SPEED);
    uint32_t t_max = (t_x > t_y) ? t_x : t_y;
    xy_wait_ms = t_max + XY_MOVE_TIME_MARGIN_MS;
    if (xy_wait_ms < XY_MOVE_TIME_MIN_MS) {
        xy_wait_ms = XY_MOVE_TIME_MIN_MS;
    }

    emm_motor_reached[1] = emm_motor_reached[2] = emm_motor_reached[3] = 0;

    // 加入 1ms 延时保护 CAN 接收端不被冲爆
    // 1/2 号电机现在归逻辑Y轴管，用 dest_y 算出来的方向/脉冲数、Y_AXIS_SPEED
    Emm_V5_Pos_Control(1, dir_y_main,   Y_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_y, 1, 1);
    HAL_Delay(1);
    Emm_V5_Pos_Control(2, dir_y_mirror, Y_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_y, 1, 1);
    HAL_Delay(1);
    // 3 号电机现在归逻辑X轴管，用 dest_x 算出来的方向/脉冲数、X_AXIS_SPEED
    Emm_V5_Pos_Control(3, dir_x_main,   X_AXIS_SPEED, XY_AXIS_ACCEL, abs_pulses_x, 1, 1);
    HAL_Delay(1);

    Emm_V5_Synchronous_motion(0);

    motor_pos_x = dest_x;
    motor_pos_y = dest_y;
}

/**
  * @brief  【绝对位置模式】控制 X/Y 移动到指定平面坐标（带软件行程限位）
  * @note   X/Y 右侧硬件限位开关已拆除，这里在真正下发运动指令前，先用
  *         X_AXIS_MIN/MAX_MM、Y_AXIS_MIN/MAX_MM 做软件行程限位：目标坐标
  *         超出范围会被夹到边界值，而不是原样执行，避免越程撞坏机构。
  *         正常业务指令（STATE_MOVE_TO_CURR / STATE_MOVE_TO_TARGET）
  *         都走这个函数；回零退让走不带限位的 Move_XY_Core()。
  */
static void Move_XY_NonBlocking(float dest_x, float dest_y) {
    // ---- 软件行程限位（替代已拆除的X/Y右限位开关）----
    float clamped_x = Clamp_Float(dest_x, X_AXIS_MIN_MM, X_AXIS_MAX_MM);
    float clamped_y = Clamp_Float(dest_y, Y_AXIS_MIN_MM, Y_AXIS_MAX_MM);
    Move_XY_Core(clamped_x, clamped_y);
}

/**
  * @brief  拼图机主业务状态机
  */
void Puzzle_Task_Run(void)
{
    // 每次循环都检查一下蜂鸣器该不该关，非阻塞
    Buzzer_Update();

    // ================= 全局硬限位紧急保护 =================
    // 注意：这个保护只有在回零流程结束后，机构已经退让离开开关(见
    // STATE_HOMING_BACKOFF/STATE_HOMING_BACKOFF_WAIT)才是有效的；
    // 如果回零后开关仍处于持续触发状态，这里会在电机刚收到运动指令的
    // 下一次循环里就立刻把它急停掉，表现为"电机不动"。
    //
    // KEY_XR / KEY_YR 对应的右侧限位开关硬件已拆除，不再作为急停触发源，
    // 右侧越程改由 Move_XY_NonBlocking() 里的软件限位(X/Y_AXIS_MAX_MM)防护，
    // 这里只保留左侧回零基准开关(KEY_XL/KEY_YL)的碰撞急停。
    if (sys_state == STATE_WAIT_CURR_ARRIVE || sys_state == STATE_WAIT_TARGET_ARRIVE) {
        if (IS_KEY_XL_TRIGGERED() || IS_KEY_YL_TRIGGERED()) {

            Emm_V5_Stop_Now(1, 0);
            HAL_Delay(1);
            Emm_V5_Stop_Now(2, 0);
            HAL_Delay(1);
            Emm_V5_Stop_Now(3, 0);

            sys_state = STATE_IDLE;
            return;
        }
    }

    static uint8_t x_homed = 0;
    static uint8_t y_homed = 0;

    // ================= 正常的状态机逻辑 =================
    switch(sys_state) {
        case STATE_IDLE:
            break;

        case STATE_MOVE_TO_CURR:
            if (first_run_flag == 1) {
                Buzzer_Beep();      // 仅上电或回零后的第一次抓取任务，鸣一声提示
                first_run_flag = 0; // 响过一次后清零，后续数据发来不再响
            }
            Move_XY_NonBlocking(cur_x, cur_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_CURR_ARRIVE;
            break;

        case STATE_WAIT_CURR_ARRIVE:
            // 不再读取电机位置反馈判断到位，改为按估算耗时(xy_wait_ms)纯延时等待
            if (HAL_GetTick() - state_tick >= xy_wait_ms) {
                sys_state = STATE_Z_DOWN_CATCH;
            }
            break;

        case STATE_Z_DOWN_CATCH:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);
            sys_state = STATE_WAIT_Z_DOWN_CATCH;
            break;

        case STATE_WAIT_Z_DOWN_CATCH:
            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                RELAY_ON();
                state_tick = HAL_GetTick();
                sys_state = STATE_Z_UP_CATCH;
            }
            break;

        case STATE_Z_UP_CATCH:
            if (HAL_GetTick() - state_tick > Z_MAGNET_ON_SETTLE_MS) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                state_tick = HAL_GetTick();
                sys_state = STATE_WAIT_Z_UP_CATCH;
            }
            break;

        case STATE_WAIT_Z_UP_CATCH:
            if (HAL_GetTick() - state_tick > Z_AXIS_LIFT_TRAVEL_MS) {
                sys_state = STATE_ROTATE_TO_TARGET;
            }
            break;

        case STATE_ROTATE_TO_TARGET:
            {
                // QD4310_SetStepAngle() 走的是 QD4310_CMD_STEP_ANGLE(步进/相对
                // 指令)：每次调用都是"在当前角度基础上再转 step_angle 这么多"，
                // 不是绝对角度。上位机下发的 cur_theta 就是这次想要转动的增量
                // (单位：度)，这里只需要转成弧度后原样传给QD4310——之前多做了
                // 一次"cur_theta - 上次角度"的差值计算，等于把相对指令硬套成
                // 绝对角度模拟，结果当上位机连续两次发相同角度值时(想要的是
                // "再转一次")，差值算出来是0，电机就不转了，这正是你遇到的问题。
                // ⚠️ 上位机的角度正负方向定义和电机实际转动方向刚好相反，
                // 这里取反一下：上位机发+60°，电机应该转-60°(反向)。
                float delta_theta_rad = -cur_theta * PI_CONST / 180.0f;
                QD4310_SetStepAngle(&Motor_5, delta_theta_rad);
            }
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_ROTATE_ARRIVE;
            break;

        case STATE_WAIT_ROTATE_ARRIVE:
            // 纯延时等待旋转轴到位，等到位后再移动XY，避免"边转边移"造成的摆动
            if (HAL_GetTick() - state_tick > ROTATE_SETTLE_MS) {
                sys_state = STATE_MOVE_TO_TARGET;
            }
            break;

        case STATE_MOVE_TO_TARGET:
            // 与 Move_XY_NonBlocking 内部风格保持一致，加 1ms 延时保护 CAN 接收端
            HAL_Delay(1);
            Move_XY_NonBlocking(tgt_x, tgt_y);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_TARGET_ARRIVE;
            break;

        case STATE_WAIT_TARGET_ARRIVE:
            // 不再读取电机位置反馈判断到位，改为按估算耗时(xy_wait_ms)纯延时等待
            if (HAL_GetTick() - state_tick >= xy_wait_ms) {
                sys_state = STATE_Z_DOWN_RELEASE;
            }
            break;

        case STATE_Z_DOWN_RELEASE:
            // 不再用 QD4310_SetSpeed() 一直降到触发 KEY_Z 为止(那样会完全
            // 落地/贴近已放置好的相邻铁片，电磁铁容易被旁边铁片吸走导致
            // 放置位置跑偏)。改成用步进模式只下降 Z_AXIS_DROP_RAD 这一小段，
            // 留出悬空高度，后面直接断电磁铁"投放"下去。
            QD4310_SetStepAngle(&Motor_4, Z_AXIS_DROP_RAD);
            state_tick = HAL_GetTick();
            sys_state = STATE_WAIT_Z_DOWN_RELEASE;
            break;

        case STATE_WAIT_Z_DOWN_RELEASE:
            // 这一步只是降了一小段悬空高度，不再靠 KEY_Z 触发判断，改用
            // 延时等待下降到位；到位后直接断开电磁铁，拼图块自由落下。
            if (HAL_GetTick() - state_tick > Z_AXIS_DROP_TRAVEL_MS) {
                RELAY_OFF();
                state_tick = HAL_GetTick();
                sys_state = STATE_Z_UP_RELEASE;
            }
            break;

        case STATE_Z_UP_RELEASE:
            if (HAL_GetTick() - state_tick > Z_MAGNET_OFF_SETTLE_MS) {
                // 抬回刚才下降的 Z_AXIS_DROP_RAD，回到"运输高度"，方向与
                // 下降相反，所以取负号(和 Z_AXIS_LIFT_RAD 负值=向上是同一套约定)。
                QD4310_SetStepAngle(&Motor_4, -Z_AXIS_DROP_RAD);
                state_tick = HAL_GetTick();
                sys_state = STATE_WAIT_Z_UP_RELEASE;
            }
            break;

        case STATE_WAIT_Z_UP_RELEASE:
            if (HAL_GetTick() - state_tick > Z_AXIS_DROP_TRAVEL_MS) {
                Send_Finish_Ack_To_Pi();
                sys_state = STATE_IDLE;
            }
            break;

        /* ==================== 阶段 3：原点回零流程 ==================== */
        case STATE_HOMING_START:
            x_homed = 0;
            y_homed = 0;

            // 1/2 号电机(现为逻辑Y轴)必须反转，3号电机(现为逻辑X轴)，同时加入 1ms 延时
            // 注意：这里是直接按电机编号发送速度指令，不经过 Move_XY_Core()，
            // 所以方向位仍然是电机物理编号对应的原始方向，不受XY轴互换影响。
            Emm_V5_Vel_Control(1, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);
            Emm_V5_Vel_Control(2, 0, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);
            Emm_V5_Vel_Control(3, 1, XY_HOMING_SPEED, XY_AXIS_ACCEL, 1);
            HAL_Delay(1);

            Emm_V5_Synchronous_motion(0);
            sys_state = STATE_HOMING_WAIT_XY;
            break;

        case STATE_HOMING_WAIT_XY:
            // KEY_XL 物理装在 1/2 号电机所在的机械轴上，该机械轴现在对应
            // 软件里的【Y轴】(见 Move_XY_Core 的电机映射说明)，所以触发后
            // 置的是 y_homed，而不是原来的 x_homed。
            if (!y_homed && IS_KEY_XL_TRIGGERED()) {
                Emm_V5_Stop_Now(1, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2, 0);
                y_homed = 1;
            }
            // KEY_YL 物理装在 3 号电机所在的机械轴上，该机械轴现在对应
            // 软件里的【X轴】，所以触发后置的是 x_homed。
            if (!x_homed && IS_KEY_YL_TRIGGERED()) {
                Emm_V5_Stop_Now(3, 0);
                x_homed = 1;
            }

            if (x_homed && y_homed) {
                // 在撞开关的位置先清零一次坐标，把"开关触发点"标定为坐标0，
                // 这样下面的退让距离才能用绝对位置模式准确地移动指定距离。
                Emm_V5_Reset_CurPos_To_Zero(1);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(2);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(3);

                motor_pos_x = 0;
                motor_pos_y = 0;

                sys_state = STATE_HOMING_BACKOFF;
            }
            break;

        case STATE_HOMING_BACKOFF:
            // 退让方向推导(退让 = 反转撞开关时的方向)：
            // - 1/2号电机(逻辑Y轴)回零时 dir=1(主轴1号)，对应 dest_y<0；
            //   反转需要 dir=0，即 dest_y>=0，所以退让给 dest_y = +HOMING_BACKOFF_MM
            // - 3号电机(逻辑X轴)回零时 dir=1，对应 dest_x<0；
            //   反转需要 dir=0，即 dest_x>=0，所以退让给 dest_x = +HOMING_BACKOFF_MM
            // 如果实测发现退让方向反了(比如退让后开关反而触发得更狠)，
            // 把对应符号改成负值即可。
            // 注意：这里用不带限位的 Move_XY_Core()，因为退让目标是负坐标场景下
            // 会被 Move_XY_NonBlocking() 里的 X/Y_AXIS_MIN_MM=0 夹到0、导致退让失效。
            Move_XY_Core(+HOMING_BACKOFF_MM, +HOMING_BACKOFF_MM);
            state_tick = HAL_GetTick();
            sys_state = STATE_HOMING_BACKOFF_WAIT;
            break;

        case STATE_HOMING_BACKOFF_WAIT:
            // 用"开关已释放"作为主要判据，超时作为兜底(防止开关粘连/接线问题导致死等)
            if ((!IS_KEY_XL_TRIGGERED() && !IS_KEY_YL_TRIGGERED())
                 || (HAL_GetTick() - state_tick > HOMING_BACKOFF_TIMEOUT_MS)) {

                // 退让完成后，在这个"安全脱离开关"的位置重新清零坐标系。
                // 这一步很关键：如果不重新清零，后续坐标系的(0,0)仍然停留在
                // 开关触发点上，用户一旦下发 x=0 或 y=0 就会立刻再次顶上限位
                // 开关，触发前面的硬限位急停保护。
                Emm_V5_Reset_CurPos_To_Zero(1);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(2);
                HAL_Delay(1);
                Emm_V5_Reset_CurPos_To_Zero(3);

                motor_pos_x = 0;
                motor_pos_y = 0;

                sys_state = STATE_HOMING_Z_DOWN;
                state_tick = HAL_GetTick(); // 供下面 Z 轴回零超时保护计时使用
            }
            break;

        case STATE_HOMING_Z_DOWN:
            QD4310_SetSpeed(&Motor_4, -Z_AXIS_DOWN_SPEED);

            if (IS_KEY_Z_TRIGGERED()) {
                QD4310_SetSpeed(&Motor_4, 0.0f);
                state_tick = HAL_GetTick();
                sys_state = STATE_HOMING_Z_UP;
            }
            else if (HAL_GetTick() - state_tick > Z_HOMING_TIMEOUT_MS) {
                // Z轴限位开关迟迟未触发：可能开关故障、接线松动或机械卡滞，
                // 继续下压有撞坏机构/夹手风险，立即停止并进入报警状态。
                QD4310_SetSpeed(&Motor_4, 0.0f);
                sys_state = STATE_FAULT_TIMEOUT;
            }
            break;

        case STATE_HOMING_Z_UP:
            if (HAL_GetTick() - state_tick > Z_AXIS_HOMING_LIFT_TRAVEL_MS) {
                QD4310_SetStepAngle(&Motor_4, Z_AXIS_LIFT_RAD);
                Send_Homing_Done_To_Pi(); // 回零流程全部完成，上报给上位机
                Buzzer_Beep(); // 回零完成，鸣一声提示
                first_run_flag = 1;       // 新增：回零完毕重置标志位，使得下一条新数据发来时能再次响
                sys_state = STATE_IDLE;
            }
            break;

        /* ==================== 异常报警状态 ==================== */
        case STATE_FAULT_TIMEOUT: {
            // 停机报警状态：只在首次进入时发一次停止指令，避免每次循环都
            // 往CAN总线灌相同的停止帧。
            // 注意：目前 uart_protocol.c 收到新指令会直接改写 sys_state，
            // 会绕过这里的报警状态；如果需要"报警后必须人工确认才能继续"，
            // 建议后续在协议层加一条"清故障/复位"指令，并在收到普通运行
            // 指令时先判断 sys_state == STATE_FAULT_TIMEOUT 就拒绝执行。
            static uint8_t fault_stop_issued = 0;
            if (!fault_stop_issued) {
                Emm_V5_Stop_Now(1, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(2, 0);
                HAL_Delay(1);
                Emm_V5_Stop_Now(3, 0);
                QD4310_SetSpeed(&Motor_4, 0.0f);
                fault_stop_issued = 1;
            }
            break;
        }
    }
}