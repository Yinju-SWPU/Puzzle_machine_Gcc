#ifndef __PUZZLE_CONFIG_H
#define __PUZZLE_CONFIG_H

#include "main.h"
#include "gpio.h"

/* ---------------- 1. 电机速度与加减速配置 ---------------- */
// ⚠️ 电机与逻辑轴映射说明（为了和上位机XY坐标系对齐，已互换，物理接线/电机ID未变）：
//    - 逻辑X轴 = 3号电机（原来代码里叫"Y轴电机"的那个）
//    - 逻辑Y轴 = 1号(主)+2号(镜像副轴)电机（原来代码里叫"X轴电机"的那两个）
//    下面 X_AXIS_SPEED 用在3号电机上，Y_AXIS_SPEED 用在1/2号电机上。
#define X_AXIS_SPEED        500  // 逻辑X轴(3号电机)默认运行速度 (RPM)
#define Y_AXIS_SPEED        500  // 逻辑Y轴(1/2号电机)默认运行速度 (RPM)
#define XY_AXIS_ACCEL       200    // XY轴加速度档位 (0-255)
#define XY_HOMING_SPEED     50   // XY轴回零触碰微动时的慢速 (RPM)

#define Z_AXIS_DOWN_SPEED   (-100.0f) // Z轴下降速度 (RPM)
#define Z_AXIS_LIFT_RAD     (-6.0f)   // Z轴抬起固定弧度

/* ---------------- 2. 机械与脉冲物理映射 ---------------- */
#define PULLEY_DIAMETER     14.0f  // 皮带轮直径 (mm)
#define PI_CONST            3.14159265f
#define EMM_PULSES_PER_REV  3200.0f // 张大头16细分下的一圈脉冲数
#define PULSES_PER_MM       (EMM_PULSES_PER_REV / (PULLEY_DIAMETER * PI_CONST)) // 脉冲/mm

/* ---------------- 3. 微动开关与继电器映射 ---------------- */
// 根据你的 CubeMX 引脚 Label 绑定微动开关 (低电平触发)
#define IS_KEY_Z_TRIGGERED()  (HAL_GPIO_ReadPin(KEY_Z_GPIO_Port, KEY_Z_Pin) == GPIO_PIN_RESET)
#define IS_KEY_XL_TRIGGERED() (HAL_GPIO_ReadPin(KEY_XL_GPIO_Port, KEY_XL_Pin) == GPIO_PIN_RESET)
#define IS_KEY_YL_TRIGGERED() (HAL_GPIO_ReadPin(KEY_YL_GPIO_Port, KEY_YL_Pin) == GPIO_PIN_RESET)

// 电磁铁继电器 控制宏定义，RELAY_ON() 吸合，RELAY_OFF() 断开
#define RELAY_ON()            HAL_GPIO_WritePin(RELAY_GPIO_Port, RELAY_Pin, GPIO_PIN_SET)
#define RELAY_OFF()           HAL_GPIO_WritePin(RELAY_GPIO_Port, RELAY_Pin, GPIO_PIN_RESET)

// 有源蜂鸣器 控制宏定义，高电平触发
// ⚠️ CubeMX 里 PE2 的 Label 实际打的是小写 "buzzer"，生成的宏名跟着是
// buzzer_GPIO_Port/buzzer_Pin(全小写)，不是 BUZZER_xxx。如果后续把标签改成
// 大写 BUZZER 重新生成代码，记得把下面两个引用也同步改成大写。
#define BUZZER_ON()            HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET)
#define BUZZER_OFF()           HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET)

/* ---------------- 4. 串口协议控制字 ---------------- */
#define CMD_START_RUN       0x06
#define CMD_FINISH_ACK      0x07
#define CMD_GO_HOME         0x08
#define CMD_HOMING_DONE      0x09  // 下位机->上位机：回零流程完成上报，数据结构同CMD_FINISH_ACK/CMD_GO_HOME(无payload)

/* ---------------- 5. XY轴软件行程限位 ----------------
 * X/Y 轴右侧硬件限位开关已拆除，靠软件限位代替，防止越程撞坏机构。
 * 坐标单位与协议一致，统一为 mm；0点对应回零基准开关(KEY_XL / KEY_YL)。
 *
 * ⚠️ 因为逻辑X/Y轴已经和电机互换(见第1节说明)，这里的数值也跟着换了：
 *    逻辑X轴现在是3号电机所在机械轴，物理行程是原来"31cm(Y轴)"那根；
 *    逻辑Y轴现在是1/2号电机所在机械轴，物理行程是原来"21cm(X轴)"那根。
 *    如果两根轴的实际物理行程本来就相等，这两个值改不改都无所谓；
 *    如果不相等，务必确认下面数值对应的是正确的物理轴，否则会在还没
 *    真正到达机械极限时就被软件限位夹住，或者更糟——限位设晚了导致真撞上去。
 */
#define X_AXIS_MIN_MM        0.0f      // 逻辑X轴(3号电机)最小位置(mm)，对应 KEY_YL 原点
#define X_AXIS_MAX_MM        310.0f    // 逻辑X轴(3号电机)最大位置(mm) = 31cm
#define Y_AXIS_MIN_MM        0.0f      // 逻辑Y轴(1/2号电机)最小位置(mm)，对应 KEY_XL 原点
#define Y_AXIS_MAX_MM        210.0f    // 逻辑Y轴(1/2号电机)最大位置(mm) = 21cm

/* ---------------- 6. 各动作等待时间配置 ----------------
 * 全部改为纯延时判断到位，不再依赖 CAN 读电机反馈。
 * 如果实测发现某个动作还没真正到位就进入下一步(比如电磁铁还没吸稳就抬升、
 * 旋转还没转到位就开始移动XY)，把对应的延时调大即可；反之若发现等待时间
 * 明显过长导致节拍变慢，可以适当调小，但建议保留一定余量。
 */

// --- XY轴移动到位延时(按距离/转速自动估算，这里只配置安全余量) ---
#define XY_MOVE_TIME_MARGIN_MS    1500u   // XY移动到位延时的安全余量(ms)：覆盖加减速斜坡、CAN指令延迟等
#define XY_MOVE_TIME_MIN_MS       50u    // XY移动到位延时的最小值(ms)，防止距离极短时算出0延时导致时序错乱

// --- Z轴抓取/放置动作延时 ---
#define Z_MAGNET_ON_SETTLE_MS     500u   // 抓取时：继电器吸合(RELAY_ON)后，等待电磁铁磁力稳定再抬Z轴的延时(ms)
#define Z_MAGNET_OFF_SETTLE_MS    500u   // 放置时：继电器断开(RELAY_OFF)后，等待拼图块与磁铁完全脱离再抬Z轴的延时(ms)
#define Z_AXIS_LIFT_TRAVEL_MS     300u   // Z轴下发"抬起"指令后，等待Z轴真正走到位的延时(ms)，抓取/放置两个方向共用
#define Z_AXIS_HOMING_LIFT_TRAVEL_MS 100u // 回零流程里Z轴抬起后的等待时间(ms)，原代码就比抓取/放置的300ms短，先保留原值

// --- 放置(release)专用：不再降到底触发KEY_Z，改成只降一小段就悬空断电磁铁"投放" ---
// 原因：完全降到底放置时，电磁铁贴近桌面/已放置好的相邻铁片，容易被旁边的
// 铁片吸附走，导致放置位置不准。改成只下降 Z_AXIS_DROP_RAD 弧度(比全降的
// Z_AXIS_LIFT_RAD小得多)，留出一段悬空高度，直接断电磁铁让拼图块自由落下。
#define Z_AXIS_DROP_RAD           4.0f    // 放置时下降的弧度(正值=向下，和 Z_AXIS_LIFT_RAD 的负值=向上是对应的方向约定)
#define Z_AXIS_DROP_TRAVEL_MS     1000u    // Z轴下降 Z_AXIS_DROP_RAD 这一小段所需的延时(ms)，需要根据实际转速现场标定微调

// --- 旋转轴(Motor_5)动作延时 ---
#define ROTATE_SETTLE_MS          300u   // 旋转轴下发角度指令后，等待旋转真正到位的延时(ms)

// --- 回零相关延时 ---
#define HOMING_BACKOFF_MM         3.0f   // 回零撞开关后退让的距离(mm)，需大于开关物理释放行程
#define HOMING_BACKOFF_TIMEOUT_MS 500u   // 退让超时兜底时间(ms)，防止开关粘连导致卡死在退让等待态
#define Z_HOMING_TIMEOUT_MS       5000u  // Z轴回零超时时间(ms)，超时视为开关故障/机械卡滞，进入报警停机

// --- 蜂鸣器提示音 ---
#define BUZZER_BEEP_MS            500u   // 蜂鸣器单次鸣叫时长(ms)，非阻塞实现，见 puzzle_logic.c 的 Buzzer_Beep()/Buzzer_Update()

#endif