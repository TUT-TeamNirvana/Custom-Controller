# 五轴自定义控制器（RoboMaster C 板 / 3×GM3510 + 2×DM-J4310 双 Pitch）

基于 **RoboMaster 开发板 C 型（STM32F407IGHx）** 开发的五轴自定义控制器电控固件，集成了 **3 颗 GM3510 电机（ID 1 / 2 / 3）** 与 **2 颗达妙 DM-J4310 电机（双 Pitch 关节）**。

核心特性：
- **单头文件全参数配置**：所有总线、电机 ID、控制策略、阻尼、重力补偿、软限位、日志与串口回传参数统一集中在 `Core/Inc/custom_ctrl_config.h`，自带编译期静态冲突与安全检查。
- **轻阻尼随动 + 双连杆重力补偿 + 松手驻停**：施加外力拖动时仅保留极轻阻尼（无回弹），叠加双 Pitch 余弦/耦合重力补偿；外力消失静止后平滑锁止在当前位置不下滑，并支持 RTT 一键重力补偿标定。
- **预留达妙 `0x7FF` 服务帧全套接口**：支持未知 ID 只读全范围扫描（并内置老版固件 `0xFD/0xCC` 探针兼容）、单电机改 ID 并写 Flash 校验、一键硬件标零（`0xFE`），同时开放底层 C 语言服务帧 API 与 RTT 运行时快捷键。
- **五轴角度实时输出**：支持 C 语言原子快照 API、SEGGER RTT 实时日志与裁判系统图传链路 `0x0302` 30 字节 DMA 非阻塞回传。

---

## 1. 硬件接线与 CAN 映射

- **开发板**：RoboMaster 开发板 C 型（`STM32F407IGHx`，12 MHz 外部晶振 → 168 MHz 主频，APB1 = 42 MHz）
- **CAN1**：`PD0`（RX）/ `PD1`（TX），**1 Mbps**（开启硬件自动重传与 Bus-Off 自动恢复，默认同时挂接 3×GM3510 与 2×DM-J4310）
- **CAN2**：`PB5`（RX）/ `PB6`（TX），**1 Mbps**（如需将 2 颗 4310 单独挂在 CAN2，只需在 `custom_ctrl_config.h` 中将 `CUSTOM_DM_CAN_BUS` 改为 `CUSTOM_BUS_CAN2`）
- **图传 / 裁判系统串口**：`USART1`（`PA9` = TX，`PB7` = RX，115200 8N1），默认 25 Hz DMA 发送 `0x0302` 自定义控制器数据帧。

| 关节 | 电机型号 | 默认控制 ID / 反馈 ID | 协议帧 | 控制方式 |
| :--- | :---: | :---: | :---: | :--- |
| **GM3510 #0** | GM3510 | 电调 ID `1`（拨码 `01`） | 控制 `0x1FF[0..1]` / 反馈 `0x205` | 随动阻力保持 |
| **GM3510 #1** | GM3510 | 电调 ID `2`（拨码 `10`） | 控制 `0x1FF[2..3]` / 反馈 `0x206` | 随动阻力保持 |
| **GM3510 #2** | GM3510 | 电调 ID `3`（拨码 `11`） | 控制 `0x1FF[4..5]` / 反馈 `0x207` | 随动阻力保持 |
| **Pitch 1** | DM-J4310 | 控制 `0x01` / 反馈 `0x11` | MIT `0x01` / 反馈 `0x11` | 轻阻尼随动 + 重力补偿 + 松手驻停 |
| **Pitch 2** | DM-J4310 | 控制 `0x02` / 反馈 `0x02`（可改 `0x12`） | MIT `0x02` / 反馈 `0x02` | 轻阻尼随动 + 重力补偿 + 松手驻停（兼容老固件） |

> 注：失能与离线态统一使用 `0xFD` 刷新达妙反馈，同时兼容支持 `0x7FF` 服务帧的新版固件与不支持 `0x7FF` 的老版固件。

---

## 2. 统一参数配置文件说明（`Core/Inc/custom_ctrl_config.h`）

所有常用参数均可直接在 `Core/Inc/custom_ctrl_config.h` 内一站式修改：

1. **CAN 总线分配**：`CUSTOM_GM3510_CAN_BUS`、`CUSTOM_DM_CAN_BUS`、`CUSTOM_DM_TOOL_CAN_BUS`。
2. **达妙服务帧工具模式（三选一，正常运行时全部置 `0`）**：
   - `CUSTOM_DM_SCAN_ENABLE`：只读全范围扫描 `0x000..0x7FE`（若未扫到自动补发 `0xFD/0xCC` 探针），绝不使能、绝不写 Flash。
   - `CUSTOM_DM_REPROG_ENABLE`：单电机未知/已知 ID 修改 + 写入 Flash + 自动回读校验（配合 `CUSTOM_DM_REPROG_OLD_ESC_ID`、`NEW_ESC_ID`、`NEW_MASTER_ID`、`NEW_CTRL_MODE` 及可选量程写入）。
   - `CUSTOM_DM_ZERO_ENABLE`：达妙电机一键硬件标零（发送 `0xFE` 并自动校验归零结果）。
3. **3×GM3510 参数区**：`CUSTOM_GM3510_{0,1,2}_ID`、`ACTIVE`、`HOLD_TORQUE`、`GRAV_FF`、`ANGLE_SIGN`、`CUSTOM_GM3510_VOLTAGE_LIMIT` 及滑动窗口测速平滑参数。
4. **2×DM-J4310 双 Pitch 参数区**：
   - 电机地址：`CUSTOM_DM_PITCH{1,2}_ESC_ID`、`MASTER_ID`、`ACTIVE`。
   - 控制策略：`CUSTOM_DM_POLICY_GRAV_HOLD`（默认：轻阻尼随动 + 重力补偿 + 松手驻停）、`MIT_DAMP`（纯阻尼）、`MIT_HOLD`（位置保持）、`READ_ONLY`（仅读角度不输出力矩）。
   - 手感与驻停参数：`KD`（拖动轻阻尼，默认 `0.08`）、`HOLD_KP`（驻停刚度，默认 `8.0`）、`HOLD_KD`（驻停阻尼，默认 `0.45`）、`BREAK_RAD`（突破驻停位移阈值，默认 `0.08 rad`）、`MOVE_VEL_THRESH`、`STOP_VEL_THRESH`、`STOP_DWELL_MS`。
   - 重力补偿参数：`CUSTOM_DM_GRAV_COUPLED`（串联双 Pitch 倾角耦合开关）、`GRAV_FF`、`GRAV_COS_GAIN`、`GRAV_COS_PHASE`、`GRAV_COUPLED_GAIN`、`MAX_TORQUE`。
   - 软限位虚拟墙：`SOFT_LIMIT_ENABLE`、`POS_MIN_RAD`、`POS_MAX_RAD`、`SOFT_LIMIT_KP`。
5. **系统与回传开关**：`CUSTOM_CTRL_AUTO_START`、`CUSTOM_CTRL_LOG_PERIOD_MS`、`CUSTOM_CTRL_REFEREE_TX_ENABLE`。

---

## 3. 轻阻尼重力补偿标定流程

推荐按以下三步快速完成双 Pitch 重力补偿标定（无需手动测量连杆重量与质心）：

1. **水平归零**：将机械臂双 Pitch 连杆摆至水平姿态，在 RTT 终端按 **`z`** 将当前姿态设为 `0.0°` 零点。
2. **一键采样标定**：松手待两轴自动进入驻停态（RTT 显示 `P1[RUN/HLD]`、`P2[RUN/HLD]`），在 RTT 按 **`g`**，程序自动依据当前驻停实测力矩反推 `grav_cos_gain` 并立即生效。
3. **微调与固化**：用手来回掰动体验手感，可用 **`4` / `5`** 选中 Pitch 1 / Pitch 2，按 **`+` / `-`** 微调拖动轻阻尼（`±0.02`），按 **`[` / `]`** 微调重力补偿系数（`±0.05 N·m`）。满意后将 RTT 打印的数值回填到 `Core/Inc/custom_ctrl_config.h` 即可永久保存。

---

## 4. 未知 ID 达妙 4310 服务帧改 ID 流程

达妙服务帧固定发送至标准帧 **`0x7FF`**：`0x33` 读寄存器、`0x55` 写寄存器、`0xAA` 存 Flash、`0xCC` 查询状态。

### 方式一：配置文件一键工具模式
1. **只读扫描（可选）**：设 `CUSTOM_DM_SCAN_ENABLE = 1`，编译烧录后打开 RTT 查看所有在线 4310 的当前 `esc_id`、`master_id`、`mode` 与 `PMAX/VMAX/TMAX`。
2. **单颗改 ID + 存 Flash（警告：总线上仅可接 1 颗 4310）**：
   - 设 `CUSTOM_DM_SCAN_ENABLE = 0`、`CUSTOM_DM_REPROG_ENABLE = 1`；
   - 保持 `CUSTOM_DM_REPROG_OLD_ESC_ID = 0xFFFFu`（自动全扫未知 ID），填写目标 `NEW_ESC_ID` / `NEW_MASTER_ID`（如 `0x01 / 0x11` 或 `0x02 / 0x12`）；
   - 编译烧录，待 RTT 打印 **`DM_REPROG SUCCESS!`** 后给该 4310 **断电重启** 生效。
3. **恢复正常运行**：将 `CUSTOM_DM_SCAN_ENABLE`、`CUSTOM_DM_REPROG_ENABLE`、`CUSTOM_DM_ZERO_ENABLE` 全部设回 `0`，核对配置表 ID 后重新编译烧录。

### 方式二：代码 API 与 RTT 运行时接口
- **底层 C API**（`Core/Inc/dm4310.h`）：`DM4310_ServiceSendRaw`、`DM4310_ServiceReadReg`、`DM4310_ServiceWriteU32`、`DM4310_ServiceWriteFloat`、`DM4310_ServiceSaveFlash`、`DM4310_ServicePollStatus`，以及状态机接口 `DM4310_ToolStartScan` / `DM4310_ToolStartReprog` / `DM4310_ToolStartZero`。
- **RTT 快捷键**：正常模式下先按 `d` 或 `x` 失能，再按 `s` 在线只读扫描、按 `p` 按配置文件目标 ID 执行单电机改号、按 `q` 退出工具恢复正常控制。

---

## 5. RTT 交互按键与裁判系统 `0x0302` 帧格式

### 5.1 RTT 终端按键说明

| 按键 | 功能说明 |
| :--- | :--- |
| `d` | 总使能 / 失能全部五轴输出 |
| `z` | 以当前姿态作为 `0.0°` 软件归零全部五轴 |
| `g` | 按当前驻停实测力矩一键自动标定双 Pitch 重力补偿系数 |
| `0`..`5` | 选中调参轴：`0` = 全部 GM3510，`1..3` = GM3510 #0..2，`4` = Pitch 1，`5` = Pitch 2 |
| `+` / `-` | 调节 GM3510 随动阻力矩（`±300`）或达妙拖动轻阻尼（`±0.02`） |
| `[` / `]` | 微调当前选中达妙轴的余弦重力补偿系数（`±0.05 N·m`） |
| `c` | 给达妙 4310 发送 `0xFB` 清除故障并尝试恢复 |
| `s` / `p` / `q` | 失能态触发 `0x7FF` 扫描 / 单电机改 ID / 退出服务帧工具 |
| `x` / 空格 | 急停（GM3510 输出清零，达妙立即下发 `0xFD` 失能） |
| `h` | 打印帮助菜单与当前总线/电机配置 |

### 5.2 裁判系统 `0x0302` 30 字节数据域（小端序）

| 字节偏移 | 数据类型 | 含义 |
| :---: | :---: | :--- |
| `0..3` | `float` | 达妙 Pitch 1 相对角度（度） |
| `4..7` | `float` | 达妙 Pitch 2 相对角度（度） |
| `8..19` | `float[3]` | 3 颗 GM3510（ID 1 / 2 / 3）相对角度（度） |
| `20..25` | `uint16_t[3]` | 3 颗 GM3510 原始编码器值（`0..8191`） |
| `26` | `uint8_t` | 在线位图（`bit0..2` = GM3510，`bit3` = Pitch 1，`bit4` = Pitch 2） |
| `27` | `uint8_t` | 状态标志（`bit0` = 总使能，`bit1` = P1 运行，`bit2` = P2 运行，`bit3` = 达妙故障） |
| `28..29` | `uint16_t` | 保留位（`0x0000`） |

---

## 6. 目录结构

```text
├── Core/
│   ├── Inc/
│   │   ├── custom_ctrl_config.h   # 统一参数配置总表（日常改参只需改此文件）
│   │   ├── custom_ctrl.h          # 五轴自定义控制器 API 与观测结构体
│   │   ├── dm4310.h               # 达妙 4310 MIT 协议与 0x7FF 服务帧/工具接口
│   │   └── bsp_can.h              # CAN1 / CAN2 双总线底层与 GM3510 驱动
│   ├── Src/                       # 驱动与主控实现
│   ├── SEGGER_RTT/                # SEGGER RTT 日志库
│   └── log/                       # 日志辅助模块
├── Drivers/                       # STM32F4 HAL 库与 CMSIS
├── cmake/                         # ARM GCC 交叉编译工具链与 CubeMX 配置
├── CMakeLists.txt / CMakePresets.json
├── stm32f407.cfg / openocd_jlink.cfg
├── flash.ps1 / rtt.ps1            # OpenOCD 一键烧录与 RTT 查看脚本
└── README.md
```

---

## 7. 编译与烧录

需要安装 `arm-none-eabi-gcc`、`cmake`、`ninja` 与 `openocd`：

```powershell
# 1. 配置并编译 Debug 固件
cmake --preset Debug
cmake --build --preset Debug

# 2. 使用 OpenOCD 烧录至 C 板（默认 CMSIS-DAP）
openocd -f stm32f407.cfg -c "program build/Debug/GM3510_CustomCtrl.elf verify reset exit"

# 或使用 J-Link 烧录
openocd -f openocd_jlink.cfg -c "program build/Debug/GM3510_CustomCtrl.elf verify reset exit"

# 也可在允许执行脚本的环境使用一键脚本
.\flash.ps1              # CMSIS-DAP
.\flash.ps1 -Probe jlink # J-Link
.\rtt.ps1                # 通过 OpenOCD RTT 查看实时日志
```
