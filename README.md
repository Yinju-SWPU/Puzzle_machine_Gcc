# Puzzle Machine · 拼图装置下位机固件

基于 **STM32G431** 的拼图自动拼接装置下位机固件。接收上位机（树莓派/PC，通过视觉识别计算出每块拼图碎片的位置和目标位置）下发的运动指令，驱动三轴龙门式机构完成"抓取 → 旋转 → 放置"的自动化拼图拼接流程。

---

## 1. 硬件架构

### 1.1 主控

- **MCU**：STM32G431（Cortex-M4，FPU）
- **主时钟**：外部 8MHz 晶振(HSE) → PLL → 170MHz 系统主频
- **通信外设**：
    - `USART1`：与上位机通信，环形 DMA 收发（`DMA1_Channel3` RX 循环模式 / `DMA1_Channel4` TX）
    - `FDCAN1`：驱动全部5颗电机，标称波特率 1Mbps

### 1.2 执行机构

| 电机编号 | 驱动库 | 承担轴 | 说明 |
|---|---|---|---|
| 1 号（主）+ 2 号（镜像副轴） | Emm_V5（张大头闭环步进） | **逻辑 Y 轴** | 皮带轮 + 同步带传动，2号与1号方向永远相反 |
| 3 号 | Emm_V5 | **逻辑 X 轴** | 同上传动结构 |
| 4 号 | QD4310 | Z 轴（升降） | 抓取/放置时上下移动 |
| 5 号 | QD4310 | 旋转轴 | 拼图块拾取后旋转到目标角度 |

> ⚠️ **逻辑轴 ≠ 电机物理编号**：为了和上位机视觉系统的 XY 坐标系对齐，代码里把"3号电机"定义为逻辑X轴、"1/2号电机"定义为逻辑Y轴，物理接线和电机 CAN 地址完全没有变化，只是软件层面的坐标映射。改动/调试时注意区分，详见 `puzzle_config.h` 第1节注释和 `puzzle_logic.c` 里 `Move_XY_Core()` 的说明。

### 1.3 传感器 / 执行器（GPIO，标签见 `.ioc`）

| CubeMX Label | 引脚 | 作用 | 触发方式 |
|---|---|---|---|
| `KEY_XL` | PD2 | 逻辑X轴（3号电机）回零基准开关 | 低电平触发，内部弱上拉 |
| `KEY_YL` | PC11 | 逻辑Y轴（1/2号电机）回零基准开关 | 低电平触发，内部弱上拉 |
| `KEY_Z` | PD0 | Z轴回零/抓取放置到位限位开关 | 低电平触发，内部弱上拉 |
| `RELAY` | PC2 | 电磁铁继电器（抓取用） | 高电平吸合 |

> X/Y 轴原本各有一个"右侧"限位开关，现已拆除，改用软件行程限位（`X_AXIS_MAX_MM` / `Y_AXIS_MAX_MM`）代替物理保护。

---

## 2. 软件架构

```
Core/                    CubeMX 生成的外设初始化代码 (gpio.c/usart.c/fdcan.c/dma.c/tim.c/i2c.c ...)
BSP/                      业务逻辑代码（本项目的核心）
├── main.c                入口：外设初始化 + 主循环(轮询串口 + 跑状态机) + FDCAN接收回调
├── puzzle_config.h        全局参数配置中心（速度、加减速、脉冲当量、延时、软件限位、协议控制字...）
├── puzzle_logic.h/.c       拼图任务状态机（核心业务逻辑）
├── uart_protocol.h/.c      与上位机的串口协议：环形缓冲解析 + CRC16校验 + 自动ACK
├── Emm_V5.h/.c             张大头闭环步进电机 CAN 指令库（1/2/3号电机，XY龙门架）
└── QD4310.h/.c             QD4310 电机 CAN 指令库（4/5号电机，Z轴+旋转轴）
```

主循环（`main.c`）非常精简：

```c
while (1) {
    UART_RingBuf_Poll();   // 解析上位机下发的指令帧
    Puzzle_Task_Run();     // 跑一次拼图任务状态机
}
```

所有耗时动作（电机运动、抓取/放置、旋转）全部通过**状态机 + 非阻塞延时**实现，不使用阻塞式 `HAL_Delay` 卡住主循环（除个别几处保护 CAN 总线不被指令冲爆的 1ms 短延时）。

---

## 3. 拼图任务状态机

`puzzle_logic.c` 里的 `Puzzle_Task_Run()` 是整个装置的大脑，`PuzzleState_t`（定义于 `puzzle_logic.h`）驱动完整流程：

```
STATE_IDLE
   │ (收到 CMD_START_RUN)
   ▼
STATE_MOVE_TO_CURR ─→ STATE_WAIT_CURR_ARRIVE          [移动到碎片当前位置]
   │
   ▼
STATE_Z_DOWN_CATCH ─→ STATE_WAIT_Z_DOWN_CATCH          [Z轴下降，靠KEY_Z限位停止]
   │ (继电器吸合)
   ▼
STATE_Z_UP_CATCH ─→ STATE_WAIT_Z_UP_CATCH              [等磁力稳定后抬升Z轴]
   │
   ▼
STATE_ROTATE_TO_TARGET ─→ STATE_WAIT_ROTATE_ARRIVE     [旋转到目标角度]
   │
   ▼
STATE_MOVE_TO_TARGET ─→ STATE_WAIT_TARGET_ARRIVE       [移动到目标位置]
   │
   ▼
STATE_Z_DOWN_RELEASE ─→ STATE_WAIT_Z_DOWN_RELEASE      [Z轴下降放置]
   │ (继电器断开)
   ▼
STATE_Z_UP_RELEASE ─→ STATE_WAIT_Z_UP_RELEASE          [抬升Z轴]
   │ (上报 CMD_FINISH_ACK)
   ▼
STATE_IDLE  （等待下一块碎片指令）


STATE_HOMING_START（收到 CMD_GO_HOME 触发）
   ▼
STATE_HOMING_WAIT_XY        [XY轴撞向KEY_XL/KEY_YL]
   ▼
STATE_HOMING_BACKOFF ─→ STATE_HOMING_BACKOFF_WAIT   [退让脱离限位开关，重新清零坐标系]
   ▼
STATE_HOMING_Z_DOWN         [Z轴下降至KEY_Z触发]
   ▼
STATE_HOMING_Z_UP           [Z轴抬升]
   │ (上报 CMD_HOMING_DONE)
   ▼
STATE_IDLE


STATE_FAULT_TIMEOUT   （Z轴回零超时等异常触发的报警停机状态，需人工检查/复位）
```

**到位判断方式**：不依赖 CAN 读电机反馈（张大头电机反馈链路曾出现过对不上的问题），全部改成**按运动距离/转速估算耗时 + 纯延时等待**，具体延时全部集中在 `puzzle_config.h` 第6节，方便统一调参。

**安全保护**：
- 全局硬限位：`STATE_WAIT_CURR_ARRIVE`/`STATE_WAIT_TARGET_ARRIVE` 期间检测到 `KEY_XL`/`KEY_YL` 触发会立即急停回 `STATE_IDLE`
- 软件行程限位：`Move_XY_NonBlocking()` 内部把目标坐标夹在 `[0, X/Y_AXIS_MAX_MM]` 范围内
- Z轴回零超时保护：`Z_HOMING_TIMEOUT_MS` 内限位开关未触发则视为故障，进入 `STATE_FAULT_TIMEOUT` 停机报警

---

## 4. 与上位机的通信协议

### 4.1 帧格式

```
AA 55 LEN CMD [PAYLOAD...] CRC_L CRC_H 0D 0A
```

| 字段 | 说明 |
|---|---|
| `AA 55` | 帧头（下位机→上位机的确认包帧头是 `BB 55`，其余字段结构相同） |
| `LEN` | `CMD` + `PAYLOAD` 的总字节数 |
| `CMD` | 指令码，见下表 |
| `PAYLOAD` | 可变长负载，视指令而定 |
| `CRC_L / CRC_H` | Modbus CRC16（poly=0xA001, init=0xFFFF），覆盖 `[AA 55 LEN CMD PAYLOAD]`，小端填入 |
| `0D 0A` | 帧尾 |

下位机收到 **CRC校验通过** 的合法帧后，会把 `AA` 换成 `BB`、其余字节原样回传，作为"已收到"确认包。

### 4.2 指令表

| CMD | 方向 | 名称 | payload | 说明 |
|---|---|---|---|---|
| `0x06` | 上位机→下位机 | `CMD_START_RUN` | 5×float32 小端：`cur_x,cur_y,cur_theta,tgt_x,tgt_y` | 下发一块拼图碎片的抓取/放置任务，`len=0x15`(21) |
| `0x07` | 下位机→上位机 | `CMD_FINISH_ACK` | 无 | 本次抓取放置任务执行完毕 |
| `0x08` | 上位机→下位机 | `CMD_GO_HOME` | 无 | 触发回零流程 |
| `0x09` | 下位机→上位机 | `CMD_HOMING_DONE` | 无 | 回零流程全部完成 |

**坐标/角度单位约定**：`cur_x/cur_y/tgt_x/tgt_y` 单位 **mm**；`cur_theta` 单位 **度(°)**，且是**相对旋转量**（QD4310步进模式原生语义：发多少度就转多少度，不是绝对朝向）。

### 4.3 一次完整交互示例

```
上位机 → AA 55 15 06 [cur_x][cur_y][cur_theta][tgt_x][tgt_y] CRC_L CRC_H 0D 0A
下位机 → BB 55 15 06 [...原样回传...] CRC_L CRC_H 0D 0A            (确认收到)
        ...执行抓取/旋转/放置...
下位机 → AA 55 01 07 CRC_L CRC_H 0D 0A                              (任务完成)
```

配套的上位机 Python 参考实现见 `piece_assembly.py` 里的 `CommLink` 类（`crc16()`/`make_frame()`/`send_move()`/`send_finish()`）。

---

## 5. 关键配置参数（`puzzle_config.h`）

| 分类 | 关键宏 | 含义 |
|---|---|---|
| 电机速度 | `X_AXIS_SPEED` / `Y_AXIS_SPEED` / `XY_AXIS_ACCEL` / `XY_HOMING_SPEED` | XY轴运行/回零速度与加减速档位 |
| 脉冲换算 | `PULLEY_DIAMETER` / `EMM_PULSES_PER_REV` / `PULSES_PER_MM` | 皮带轮直径 + 电机细分 → 每毫米脉冲数 |
| 限位开关 | `IS_KEY_XL/YL/Z_TRIGGERED()` | 开关触发判断宏 |
| 继电器 | `RELAY_ON()` / `RELAY_OFF()` | 电磁铁控制 |
| 协议控制字 | `CMD_START_RUN` 等 | 见第4节指令表 |
| 软件行程限位 | `X_AXIS_MAX_MM` / `Y_AXIS_MAX_MM` | 逻辑轴最大行程(mm)，替代已拆除的右侧限位开关 |
| 动作延时 | `XY_MOVE_TIME_MARGIN_MS` / `Z_MAGNET_ON/OFF_SETTLE_MS` / `Z_AXIS_LIFT_TRAVEL_MS` / `ROTATE_SETTLE_MS` 等 | 各动作"纯延时判到位"的等待时间，第6节统一管理 |
| 回零 | `HOMING_BACKOFF_MM` / `HOMING_BACKOFF_TIMEOUT_MS` / `Z_HOMING_TIMEOUT_MS` | 回零退让距离/超时保护 |

调参原则：**只改 `puzzle_config.h`，不用碰 `puzzle_logic.c`**——这是本项目重构时特意做的设计目标，方便现场联调时快速试参数。

---

## 6. 编译与烧录

本项目使用 **STM32CubeCLT + CMake + Ninja** 工具链（非传统 Makefile）：

```bash
# STM32CubeCLT 自带的 cmake 会自动识别 CMakePresets.json
cmake --build --preset Debug --target Puzzle_machine
```

也可以直接在 STM32CubeIDE / CLion 里以 CMake 工程方式打开构建。烧录使用 ST-LINK，通过 SWD（PA13/PA14）接口。

修改过 `.ioc` 后记得在 CubeMX 里重新生成代码（Generate Code），会自动刷新 `Core/Inc/main.h` 里的引脚宏定义（如 `RELAY_GPIO_Port`/`RELAY_Pin`），无需手动维护。

---

## 7. 已知限制 / 后续可优化方向

- **开环延时到位判断**：当前 XY/Z/旋转的"到位"判断全部依赖预估延时，不是真实位置反馈，如果电机堵转/丢步，程序发现不了，机构可能在错误位置继续执行下一步。后续如果 CAN 反馈链路问题排查清楚，可以考虑加回反馈校验作为双保险。
- **软件限位越界策略**：目前是"夹到边界值继续执行"，而不是"拒绝任务"，超出行程范围的坐标会被静默夹到边界后仍然执行——对精确放置类任务需要注意这一点。
- **`STATE_FAULT_TIMEOUT` 无自动恢复机制**：目前需要人工检查后掉电重启才能恢复，如果上位机在报警期间又发了新任务指令，会绕过报警状态直接执行，协议层还没有加"清故障"指令。
- **X轴副轴（2号电机）未参与到位校验**：只用1号（Y轴主轴）和3号（X轴）的估算耗时来判断，如果双电机负载不均导致异步，目前发现不了。

---

## 8. 安全注意事项

- 首次上电或修改过回零/限位相关参数后，**务必先手动确认回零方向正确**（避免撞坏机构），确认无误再接入自动流程。
- Z轴、旋转轴目前没有原生的"堵转保护"以外的软件超时（Z轴回零有 `Z_HOMING_TIMEOUT_MS`，但抓取/放置阶段的 Z轴下降暂无独立超时），机械上要确保 `KEY_Z` 限位开关工作可靠。
- `HOMING_BACKOFF_MM` 需要大于限位开关的实际物理释放行程，否则回零后开关可能仍处于触发状态，导致全局硬限位保护"抢跑"，表现为电机收到指令后立刻被急停。k

