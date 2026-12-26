#ifndef CUSTOM_CTRL_CONFIG_H
#define CUSTOM_CTRL_CONFIG_H

#include <stdint.h>

/* ============================================================================
 * RoboMaster C 板五轴自定义控制器 —— 统一参数配置头文件
 *   硬件配置：
 *     - 开发板：RoboMaster C 板 (STM32F407IGHx, 12 MHz HSE -> 168 MHz)
 *     - 3 颗 GM3510 电机：默认 ID = 1, 2, 3（控制帧 0x1FF，反馈帧 0x205..0x207）
 *     - 2 颗达妙 DM-J4310 电机：Pitch1 / Pitch2（MIT 模式 + 0x7FF 服务帧）
 *
 *   修改本文件即可调整全部参数：CAN 总线分配、电机 ID、服务帧改 ID、控制增益、
 *   重力前馈、方向、限幅、软限位、日志与裁判系统 0x0302 串口回传。
 * ============================================================================ */

/* ==================== 1. CAN 总线分配（1 Mbps） ====================
 *   CUSTOM_BUS_CAN1 -> CAN1 (PD0=RX, PD1=TX)
 *   CUSTOM_BUS_CAN2 -> CAN2 (PB5=RX, PB6=TX)
 *   若 3 颗 GM3510 与 2 颗 DM4310 共挂 CAN1，保持默认即可；
 *   若将 2 颗 DM4310 单独接到 CAN2，只需把 CUSTOM_DM_CAN_BUS 改为 CUSTOM_BUS_CAN2。 */
#define CUSTOM_BUS_CAN1                     1u
#define CUSTOM_BUS_CAN2                     2u

#define CUSTOM_GM3510_CAN_BUS               CUSTOM_BUS_CAN1
#define CUSTOM_DM_CAN_BUS                   CUSTOM_BUS_CAN1
#define CUSTOM_DM_TOOL_CAN_BUS              CUSTOM_DM_CAN_BUS

/* ==================== 2. 达妙 4310 服务帧工具模式（未知 ID 扫描 / 改 ID / 标零） ====================
 *   服务帧协议：Standard CAN ID = 0x7FF, DLC = 8
 *     - 0x33 读寄存器：[id_lo, id_hi, 0x33, reg, 0, 0, 0, 0]
 *     - 0x55 写寄存器：[id_lo, id_hi, 0x55, reg, v0, v1, v2, v3] (LE uint32/float)
 *     - 0xAA 保存 Flash：[id_lo, id_hi, 0xAA, 0x00, 0, 0, 0, 0]
 *     - 0xCC 刷新状态：[id_lo, id_hi, 0xCC, 0x00, ...]
 *
 *   未知 ID 改号推荐流程（参照 dk1_arm_config.h）：
 *     1) 只读扫描（可选）：设 CUSTOM_DM_SCAN_ENABLE = 1 -> 烧录看 RTT 打印的所有 4310 当前 ID/参数
 *     2) 单颗改 ID（必须只接一颗 4310）：
 *        - 设 CUSTOM_DM_REPROG_ENABLE = 1（其余工具开关为 0）
 *        - 填 CUSTOM_DM_REPROG_NEW_ESC_ID / NEW_MASTER_ID（例如 Pitch1: 0x01/0x11, Pitch2: 0x02/0x12）
 *        - 编译烧录，等待 RTT 打印 DM_REPROG SUCCESS! 后给 4310 断电重启
 *     3) 全部改完后：将以下三个开关全部设回 0，再核对第 4 节的 PITCH1 / PITCH2 ID 后编译烧录。
 *
 *   提示：正常运行时在失能状态下也可直接在 RTT 按 's' 扫描、按 'p' 按下方目标 ID 执行单电机改号。 */

/* 1 = 上电进入只读扫描模式（0x000..0x7FE 全扫，绝不使能、绝不写 Flash） */
#define CUSTOM_DM_SCAN_ENABLE               0

/* 1 = 上电进入单电机改 ID + 存 Flash 模式（警告：总线上仅可连接 1 颗达妙电机！） */
#define CUSTOM_DM_REPROG_ENABLE             0

/* 1 = 上电进入达妙电机一键标零模式（发送 0xFE 设当前位置为零点，绝不使能） */
#define CUSTOM_DM_ZERO_ENABLE               0

/* 改 ID 服务帧目标参数（用于 CUSTOM_DM_REPROG_ENABLE=1 或 RTT 运行时按 'p'）：
 *   OLD_ESC_ID = 0xFFFFu -> 自动扫描 0x000..0x7FE 查找未知旧 ID（安全防多电机误刷）
 *   OLD_ESC_ID < 0x7FFu  -> 跳过全扫，直接对该已知旧 ID 发送服务帧修改 */
#define CUSTOM_DM_REPROG_OLD_ESC_ID         0xFFFFu
#define CUSTOM_DM_REPROG_NEW_ESC_ID         0x01u
#define CUSTOM_DM_REPROG_NEW_MASTER_ID      0x11u
#define CUSTOM_DM_REPROG_NEW_CTRL_MODE      1u      /* 1=MIT, 2=POS_VEL, 3=VEL, 4=FORCE_POS */

/* 1 = 改 ID 时同时将下方 PMAX/VMAX/TMAX 写入电机寄存器并存 Flash，确保映射量程完全一致 */
#define CUSTOM_DM_REPROG_WRITE_LIMITS       0
#define CUSTOM_DM_REPROG_PMAX               12.5f
#define CUSTOM_DM_REPROG_VMAX               30.0f
#define CUSTOM_DM_REPROG_TMAX               10.0f

/* 标零目标 ESC_ID：0xFFFFu = 自动扫描单颗电机，或填写指定 ESC_ID (如 0x01u / 0x02u) */
#define CUSTOM_DM_ZERO_TARGET_ESC_ID        0xFFFFu

/* ==================== 3. 三颗 GM3510 电机参数区（ID 1 / 2 / 3） ====================
 *   GM3510 拨码规则（官方手册 V1.0）：
 *     ID 1 -> 拨码 01 (ON,  OFF) -> 反馈 0x205 -> 0x1FF DATA[0..1]
 *     ID 2 -> 拨码 10 (OFF, ON ) -> 反馈 0x206 -> 0x1FF DATA[2..3]
 *     ID 3 -> 拨码 11 (ON,  ON ) -> 反馈 0x207 -> 0x1FF DATA[4..5] */

/* 三颗 GM3510 电调 ID（允许调整映射顺序，范围 1..3 且互不重复） */
#define CUSTOM_GM3510_0_ID                  1u
#define CUSTOM_GM3510_1_ID                  2u
#define CUSTOM_GM3510_2_ID                  3u

/* 单轴激活开关（1=启用，0=屏蔽该轴输出） */
#define CUSTOM_GM3510_0_ACTIVE              1
#define CUSTOM_GM3510_1_ACTIVE              1
#define CUSTOM_GM3510_2_ACTIVE              1

/* 三轴随动阻力矩幅值（电压给定 0..CUSTOM_GM3510_VOLTAGE_LIMIT，RTT 按 +/- 每次 ±300） */
#define CUSTOM_GM3510_0_HOLD_TORQUE         7000
#define CUSTOM_GM3510_1_HOLD_TORQUE         7000
#define CUSTOM_GM3510_2_HOLD_TORQUE         6000

/* 三轴可选重力补偿前馈（-CUSTOM_GM3510_VOLTAGE_LIMIT..+CUSTOM_GM3510_VOLTAGE_LIMIT）
 * grav_out = grav_ff + grav_cos_amp * cos(rel_rad) + grav_sin_amp * sin(rel_rad) */
#define CUSTOM_GM3510_0_GRAV_FF             0
#define CUSTOM_GM3510_1_GRAV_FF             0
#define CUSTOM_GM3510_2_GRAV_FF             0
#define CUSTOM_GM3510_0_GRAV_COS_AMP        0.0f
#define CUSTOM_GM3510_1_GRAV_COS_AMP        0.0f
#define CUSTOM_GM3510_2_GRAV_COS_AMP        0.0f
#define CUSTOM_GM3510_0_GRAV_SIN_AMP        0.0f
#define CUSTOM_GM3510_1_GRAV_SIN_AMP        0.0f
#define CUSTOM_GM3510_2_GRAV_SIN_AMP        0.0f
#define CUSTOM_GM3510_GRAV_LIMIT            4500    /* GM3510 重力补偿安全上限（防持续堵转过热） */

/* 三轴输出角度正方向（+1 或 -1） */
#define CUSTOM_GM3510_0_ANGLE_SIGN          1
#define CUSTOM_GM3510_1_ANGLE_SIGN          1
#define CUSTOM_GM3510_2_ANGLE_SIGN          1

/* GM3510 全局安全与随动算法参数 */
#define CUSTOM_GM3510_VOLTAGE_LIMIT         12000   /* 单轴电压限幅（GM3510 上限 29000） */
#define CUSTOM_GM3510_HOLD_TORQUE_THRESH    0       /* 实测 torque_raw 衰减阈值（0=关闭） */
#define CUSTOM_GM3510_OFFLINE_TIMEOUT_MS    100u    /* 反馈离线判定超时 (ms) */
#define CUSTOM_GM3510_VEL_WIN_MS            8u      /* 滑动窗口测速点数 (1 kHz -> 8 ms) */
#define CUSTOM_GM3510_V_SOFT_RPM            4.0f    /* 双曲软起步拐点转速 (RPM) */
#define CUSTOM_GM3510_DAMP_DENOM_RPM        120.0f  /* 满阻力矩对应转速分母 (RPM) */
#define CUSTOM_GM3510_OUT_LPF_ALPHA         0.30f   /* 一阶输出平滑系数 (0..1) */

/* 旧工程宏名兼容映射（保持已有调用不破坏） */
#define CUSTOM_ROLL_ESC_ID                  CUSTOM_GM3510_0_ID
#define CUSTOM_PITCH_ESC_ID                 CUSTOM_GM3510_1_ID
#define CUSTOM_YAW_ESC_ID                   CUSTOM_GM3510_2_ID
#define CUSTOM_ROLL_HOLD_TORQUE             CUSTOM_GM3510_0_HOLD_TORQUE
#define CUSTOM_PITCH_HOLD_TORQUE            CUSTOM_GM3510_1_HOLD_TORQUE
#define CUSTOM_YAW_HOLD_TORQUE              CUSTOM_GM3510_2_HOLD_TORQUE
#define CUSTOM_ROLL_GRAV_FF                 CUSTOM_GM3510_0_GRAV_FF
#define CUSTOM_PITCH_GRAV_FF                CUSTOM_GM3510_1_GRAV_FF
#define CUSTOM_YAW_GRAV_FF                  CUSTOM_GM3510_2_GRAV_FF
#define CUSTOM_ROLL_ANGLE_SIGN              CUSTOM_GM3510_0_ANGLE_SIGN
#define CUSTOM_PITCH_ANGLE_SIGN             CUSTOM_GM3510_1_ANGLE_SIGN
#define CUSTOM_YAW_ANGLE_SIGN               CUSTOM_GM3510_2_ANGLE_SIGN
#define CUSTOM_VOLTAGE_LIMIT                CUSTOM_GM3510_VOLTAGE_LIMIT
#define CUSTOM_HOLD_TORQUE_THRESH           CUSTOM_GM3510_HOLD_TORQUE_THRESH
#define CUSTOM_OFFLINE_TIMEOUT_MS           CUSTOM_GM3510_OFFLINE_TIMEOUT_MS

/* ==================== 4. 两颗达妙 DM-J4310 电机参数区（Pitch1 / Pitch2） ==================== */

/* DM4310 默认 MIT 映射量程（与达妙上位机 / dk1_arm_config.h 一致） */
#define CUSTOM_DM4310_P_MAX                 12.5f   /* rad */
#define CUSTOM_DM4310_V_MAX                 30.0f   /* rad/s */
#define CUSTOM_DM4310_T_MAX                 10.0f   /* N·m */
#define CUSTOM_DM4310_KP_MAX                500.0f
#define CUSTOM_DM4310_KD_MAX                5.0f

/* 1 = 上线时自动通过 0x7FF (0x33) 服务帧读取每颗电机真实的 PMAX/VMAX/TMAX 并同步，
 *     防止电机内部量程与上方默认值不一致导致角度/力矩缩放出错；0 = 直接使用上方默认值 */
#define CUSTOM_DM4310_AUTO_READ_LIMITS      1

/* 达妙 4310 控制策略定义：
 *   CUSTOM_DM_POLICY_MIT_DAMP  (0): 纯 MIT 阻尼 + 重力补偿（无驻停）
 *   CUSTOM_DM_POLICY_MIT_HOLD  (1): MIT 固定位置保持（锁定 target_pos）
 *   CUSTOM_DM_POLICY_READ_ONLY (2): 仅失能轮询读取角度，绝不输出力矩
 *   CUSTOM_DM_POLICY_GRAV_HOLD (3): 【推荐】轻阻尼随动 + 重力补偿 + 松手自动停在当前位置 */
#define CUSTOM_DM_POLICY_MIT_DAMP           0u
#define CUSTOM_DM_POLICY_MIT_HOLD           1u
#define CUSTOM_DM_POLICY_READ_ONLY          2u
#define CUSTOM_DM_POLICY_GRAV_HOLD          3u

/* 双 Pitch 重力补偿几何耦合与驻停切换过渡时间 */
#define CUSTOM_DM_GRAV_COUPLED              1       /* 1=串联双 Pitch(Pitch2 倾角=θ1+θ2), 0=两轴独立 */
#define CUSTOM_DM_HOLD_RAMP_MS              120u    /* 静止后渐入驻停斜坡时间 (ms，平滑无冲击) */
#define CUSTOM_DM_RELEASE_RAMP_MS           40u     /* 施加外力后释放驻停斜坡时间 (ms，跟手无顿挫) */

/* 达妙定时与保护参数 */
#define CUSTOM_DM_STARTUP_DELAY_MS          800u    /* 上电等待 4310 就绪时间 (ms) */
#define CUSTOM_DM_CTRL_PERIOD_MS            2u      /* MIT 控制帧周期 (2 ms = 500 Hz) */
#define CUSTOM_DM_POLL_PERIOD_MS            20u     /* 失能/只读态 0xFD 状态轮询周期 (50 Hz) */
#define CUSTOM_DM_FEEDBACK_TIMEOUT_MS       200u    /* 运行中反馈超时保护 (ms) */
#define CUSTOM_DM_ENABLE_TIMEOUT_MS         250u    /* 使能握手超时 (ms) */

/* --- DM4310 Pitch 1 参数 --- */
#define CUSTOM_DM_PITCH1_ACTIVE             1       /* 1=启用, 0=暂未接入时关闭 */
#define CUSTOM_DM_PITCH1_ESC_ID             0x01u   /* 电机接收 CAN ID（修改 ID 后填这里） */
#define CUSTOM_DM_PITCH1_MASTER_ID          0x11u   /* 电机反馈 Master ID（建议 0x10 + ESC_ID） */
#define CUSTOM_DM_PITCH1_POLICY             CUSTOM_DM_POLICY_GRAV_HOLD
#define CUSTOM_DM_PITCH1_KP                 0.0f    /* MIT_HOLD 模式刚度（GRAV_HOLD 模式不用此项） */
#define CUSTOM_DM_PITCH1_KD                 0.08f   /* 施加外力拖动时的轻阻尼（RTT +/- 步进 0.02） */
#define CUSTOM_DM_PITCH1_HOLD_KP            8.0f    /* 外力消失松手后的驻停刚度 (N·m/rad) */
#define CUSTOM_DM_PITCH1_HOLD_KD            0.45f   /* 外力消失松手后的驻停阻尼（临界阻尼不震荡） */
#define CUSTOM_DM_PITCH1_BREAK_RAD          0.08f   /* 施加外力突破驻停的位移阈值 (rad, ~4.6°) */
#define CUSTOM_DM_PITCH1_MOVE_VEL_THRESH    0.25f   /* 施加外力突破驻停的速度阈值 (rad/s) */
#define CUSTOM_DM_PITCH1_STOP_VEL_THRESH    0.10f   /* 判定外力消失静止的速度阈值 (rad/s) */
#define CUSTOM_DM_PITCH1_STOP_DWELL_MS      100u    /* 静止持续该时长后锁定当前位置 (ms) */
#define CUSTOM_DM_PITCH1_GRAV_FF            0.0f    /* 常值重力补偿前馈 (N·m) */
#define CUSTOM_DM_PITCH1_GRAV_COS_GAIN      0.0f    /* 本连杆余弦重力补偿 k1*cos(θ1+φ1) (N·m，RTT 按 g 可一键标定，[/] 微调) */
#define CUSTOM_DM_PITCH1_GRAV_COS_PHASE     0.0f    /* 水平零相位偏置 φ1 (rad，0=水平，±1.5708=竖直为零点) */
#define CUSTOM_DM_PITCH1_GRAV_COUPLED_GAIN  0.0f    /* 串联小臂耦合重力补偿 k12*cos(θ1+θ2+φ2) (N·m) */
#define CUSTOM_DM_PITCH1_MAX_TORQUE         3.0f    /* 前馈/虚拟墙力矩软限幅 (N·m, <= T_MAX) */
#define CUSTOM_DM_PITCH1_ANGLE_SIGN         1       /* 角度输出方向 (+1 或 -1) */
#define CUSTOM_DM_PITCH1_ZERO_OFFSET_RAD    0.0f    /* 软件固定零点偏移 (rad) */
#define CUSTOM_DM_PITCH1_SOFT_LIMIT_ENABLE  0       /* 1=开启软限位虚拟墙, 0=关闭 */
#define CUSTOM_DM_PITCH1_POS_MIN_RAD        (-3.1415927f)
#define CUSTOM_DM_PITCH1_POS_MAX_RAD        ( 3.1415927f)
#define CUSTOM_DM_PITCH1_SOFT_LIMIT_KP      6.0f    /* 软限位回弹刚度 (N·m/rad) */

/* --- DM4310 Pitch 2 参数 --- */
#define CUSTOM_DM_PITCH2_ACTIVE             1       /* 1=启用, 0=暂未接入时关闭 */
#define CUSTOM_DM_PITCH2_ESC_ID             0x02u   /* 电机接收 CAN ID（实测 0x002） */
#define CUSTOM_DM_PITCH2_MASTER_ID          0x02u   /* 电机反馈 Master ID（实测老固件回 0x002；若上位机改为 0x12 同步改这里） */
#define CUSTOM_DM_PITCH2_POLICY             CUSTOM_DM_POLICY_GRAV_HOLD
#define CUSTOM_DM_PITCH2_KP                 0.0f    /* MIT_HOLD 模式刚度（GRAV_HOLD 模式不用此项） */
#define CUSTOM_DM_PITCH2_KD                 0.08f   /* 施加外力拖动时的轻阻尼（RTT +/- 步进 0.02） */
#define CUSTOM_DM_PITCH2_HOLD_KP            8.0f    /* 外力消失松手后的驻停刚度 (N·m/rad) */
#define CUSTOM_DM_PITCH2_HOLD_KD            0.45f   /* 外力消失松手后的驻停阻尼（临界阻尼不震荡） */
#define CUSTOM_DM_PITCH2_BREAK_RAD          0.08f   /* 施加外力突破驻停的位移阈值 (rad, ~4.6°) */
#define CUSTOM_DM_PITCH2_MOVE_VEL_THRESH    0.25f   /* 施加外力突破驻停的速度阈值 (rad/s) */
#define CUSTOM_DM_PITCH2_STOP_VEL_THRESH    0.10f   /* 判定外力消失静止的速度阈值 (rad/s) */
#define CUSTOM_DM_PITCH2_STOP_DWELL_MS      100u    /* 静止持续该时长后锁定当前位置 (ms) */
#define CUSTOM_DM_PITCH2_GRAV_FF            0.0f    /* 常值重力补偿前馈 (N·m) */
#define CUSTOM_DM_PITCH2_GRAV_COS_GAIN      0.0f    /* 本连杆余弦重力补偿 k2*cos(θ2_world+φ2) (N·m，RTT 按 g 可一键标定，[/] 微调) */
#define CUSTOM_DM_PITCH2_GRAV_COS_PHASE     0.0f    /* 水平零相位偏置 φ2 (rad，0=水平，±1.5708=竖直为零点) */
#define CUSTOM_DM_PITCH2_GRAV_COUPLED_GAIN  0.0f    /* 保留（Pitch2 不需要向后耦合，默认 0） */
#define CUSTOM_DM_PITCH2_MAX_TORQUE         3.0f    /* 前馈/虚拟墙力矩软限幅 (N·m, <= T_MAX) */
#define CUSTOM_DM_PITCH2_ANGLE_SIGN         1       /* 角度输出方向 (+1 或 -1) */
#define CUSTOM_DM_PITCH2_ZERO_OFFSET_RAD    0.0f    /* 软件固定零点偏移 (rad) */
#define CUSTOM_DM_PITCH2_SOFT_LIMIT_ENABLE  0       /* 1=开启软限位虚拟墙, 0=关闭 */
#define CUSTOM_DM_PITCH2_POS_MIN_RAD        (-3.1415927f)
#define CUSTOM_DM_PITCH2_POS_MAX_RAD        ( 3.1415927f)
#define CUSTOM_DM_PITCH2_SOFT_LIMIT_KP      6.0f    /* 软限位回弹刚度 (N·m/rad) */

/* ==================== 5. 系统启动、RTT 日志与裁判系统回传 ==================== */

/* 1 = 上电检测到任意已启用电机在线后自动使能；0 = 上电失能，等待 RTT 按 'd' 启动 */
#define CUSTOM_CTRL_AUTO_START              1

/* RTT 状态日志周期 (ms) */
#define CUSTOM_CTRL_LOG_PERIOD_MS           200u

/* 裁判系统图传链路自定义控制器串口回传（USART1 PA9=TX / PB7=RX, 115200 8N1）
 * 1 = 开启 0x0302 30 字节五轴角度帧 DMA 非阻塞回传；0 = 仅 RTT / C API 读取 */
#define CUSTOM_CTRL_REFEREE_TX_ENABLE       1
#define CUSTOM_CTRL_REFEREE_TX_PERIOD_MS    40u     /* 25 Hz（裁判系统上限 30 Hz） */

/* ==================== 6. 编译期静态安全检查 ==================== */

_Static_assert(CUSTOM_GM3510_CAN_BUS == CUSTOM_BUS_CAN1 || CUSTOM_GM3510_CAN_BUS == CUSTOM_BUS_CAN2,
               "CUSTOM_GM3510_CAN_BUS must be CUSTOM_BUS_CAN1 or CUSTOM_BUS_CAN2");
_Static_assert(CUSTOM_DM_CAN_BUS == CUSTOM_BUS_CAN1 || CUSTOM_DM_CAN_BUS == CUSTOM_BUS_CAN2,
               "CUSTOM_DM_CAN_BUS must be CUSTOM_BUS_CAN1 or CUSTOM_BUS_CAN2");
_Static_assert(CUSTOM_DM_TOOL_CAN_BUS == CUSTOM_BUS_CAN1 || CUSTOM_DM_TOOL_CAN_BUS == CUSTOM_BUS_CAN2,
               "CUSTOM_DM_TOOL_CAN_BUS must be CUSTOM_BUS_CAN1 or CUSTOM_BUS_CAN2");

_Static_assert(((CUSTOM_DM_SCAN_ENABLE != 0) + (CUSTOM_DM_REPROG_ENABLE != 0) +
                (CUSTOM_DM_ZERO_ENABLE != 0)) <= 1,
               "Enable at most ONE of CUSTOM_DM_SCAN_ENABLE, CUSTOM_DM_REPROG_ENABLE, CUSTOM_DM_ZERO_ENABLE");

/* 服务帧改 ID / 标零合法性检查 */
_Static_assert(CUSTOM_DM_REPROG_OLD_ESC_ID == 0xFFFFu || CUSTOM_DM_REPROG_OLD_ESC_ID < 0x7FFu,
               "CUSTOM_DM_REPROG_OLD_ESC_ID must be 0xFFFF (auto) or < 0x7FF");
_Static_assert(CUSTOM_DM_REPROG_NEW_ESC_ID < 0x7FFu,
               "CUSTOM_DM_REPROG_NEW_ESC_ID must be < 0x7FF");
_Static_assert(CUSTOM_DM_REPROG_NEW_MASTER_ID < 0x7FFu,
               "CUSTOM_DM_REPROG_NEW_MASTER_ID must be < 0x7FF");
_Static_assert(CUSTOM_DM_REPROG_NEW_ESC_ID != CUSTOM_DM_REPROG_NEW_MASTER_ID,
               "CUSTOM_DM_REPROG_NEW_ESC_ID must differ from CUSTOM_DM_REPROG_NEW_MASTER_ID");
_Static_assert(CUSTOM_DM_REPROG_NEW_CTRL_MODE >= 1u && CUSTOM_DM_REPROG_NEW_CTRL_MODE <= 4u,
               "CUSTOM_DM_REPROG_NEW_CTRL_MODE must be 1..4");
_Static_assert(CUSTOM_DM_ZERO_TARGET_ESC_ID == 0xFFFFu || CUSTOM_DM_ZERO_TARGET_ESC_ID < 0x7FFu,
               "CUSTOM_DM_ZERO_TARGET_ESC_ID must be 0xFFFF (auto) or < 0x7FF");

/* GM3510 ID 与限幅检查 */
_Static_assert(CUSTOM_GM3510_0_ID >= 1u && CUSTOM_GM3510_0_ID <= 3u &&
               CUSTOM_GM3510_1_ID >= 1u && CUSTOM_GM3510_1_ID <= 3u &&
               CUSTOM_GM3510_2_ID >= 1u && CUSTOM_GM3510_2_ID <= 3u,
               "GM3510 IDs must be in 1..3");
_Static_assert(CUSTOM_GM3510_0_ID != CUSTOM_GM3510_1_ID &&
               CUSTOM_GM3510_0_ID != CUSTOM_GM3510_2_ID &&
               CUSTOM_GM3510_1_ID != CUSTOM_GM3510_2_ID,
               "GM3510 IDs must be unique");
_Static_assert(CUSTOM_GM3510_VOLTAGE_LIMIT >= 0 && CUSTOM_GM3510_VOLTAGE_LIMIT <= 29000,
               "CUSTOM_GM3510_VOLTAGE_LIMIT must be 0..29000");
_Static_assert(CUSTOM_GM3510_0_HOLD_TORQUE >= 0 && CUSTOM_GM3510_0_HOLD_TORQUE <= CUSTOM_GM3510_VOLTAGE_LIMIT &&
               CUSTOM_GM3510_1_HOLD_TORQUE >= 0 && CUSTOM_GM3510_1_HOLD_TORQUE <= CUSTOM_GM3510_VOLTAGE_LIMIT &&
               CUSTOM_GM3510_2_HOLD_TORQUE >= 0 && CUSTOM_GM3510_2_HOLD_TORQUE <= CUSTOM_GM3510_VOLTAGE_LIMIT,
               "GM3510 HOLD_TORQUE must be 0..CUSTOM_GM3510_VOLTAGE_LIMIT");
_Static_assert((CUSTOM_GM3510_0_ANGLE_SIGN == 1 || CUSTOM_GM3510_0_ANGLE_SIGN == -1) &&
               (CUSTOM_GM3510_1_ANGLE_SIGN == 1 || CUSTOM_GM3510_1_ANGLE_SIGN == -1) &&
               (CUSTOM_GM3510_2_ANGLE_SIGN == 1 || CUSTOM_GM3510_2_ANGLE_SIGN == -1),
               "GM3510 ANGLE_SIGN must be 1 or -1");
_Static_assert(CUSTOM_GM3510_VEL_WIN_MS >= 1u && CUSTOM_GM3510_VEL_WIN_MS <= 32u,
               "CUSTOM_GM3510_VEL_WIN_MS must be 1..32");

/* DM4310 双 Pitch ID 合法性与防冲突检查（允许单电机 ESC_ID == MASTER_ID，适配老固件） */
_Static_assert(CUSTOM_DM_PITCH1_ESC_ID < 0x7FFu && CUSTOM_DM_PITCH1_MASTER_ID < 0x7FFu,
               "DM Pitch1 IDs must be < 0x7FF");
_Static_assert(CUSTOM_DM_PITCH2_ESC_ID < 0x7FFu && CUSTOM_DM_PITCH2_MASTER_ID < 0x7FFu,
               "DM Pitch2 IDs must be < 0x7FF");
_Static_assert(!(CUSTOM_DM_PITCH1_ACTIVE && CUSTOM_DM_PITCH2_ACTIVE) ||
               (CUSTOM_DM_PITCH1_ESC_ID != CUSTOM_DM_PITCH2_ESC_ID &&
                CUSTOM_DM_PITCH1_ESC_ID != CUSTOM_DM_PITCH2_MASTER_ID &&
                CUSTOM_DM_PITCH2_ESC_ID != CUSTOM_DM_PITCH1_MASTER_ID &&
                ((CUSTOM_DM_PITCH1_MASTER_ID != CUSTOM_DM_PITCH2_MASTER_ID) ||
                 ((CUSTOM_DM_PITCH1_ESC_ID & 0x0Fu) != (CUSTOM_DM_PITCH2_ESC_ID & 0x0Fu)))),
               "DM Pitch1 and Pitch2 IDs conflict or have ambiguous feedback");
_Static_assert((CUSTOM_DM_PITCH1_ANGLE_SIGN == 1 || CUSTOM_DM_PITCH1_ANGLE_SIGN == -1) &&
               (CUSTOM_DM_PITCH2_ANGLE_SIGN == 1 || CUSTOM_DM_PITCH2_ANGLE_SIGN == -1),
               "DM Pitch ANGLE_SIGN must be 1 or -1");

/* 当 GM3510 与 DM4310 共用同一条 CAN 总线时，禁止 DM ID 与 0x1FF / 0x205..0x207 冲突 */
#if (CUSTOM_GM3510_CAN_BUS == CUSTOM_DM_CAN_BUS)
#define CUSTOM_ID_CONFLICTS_GM3510(id) \
    ((id) == 0x1FFu || (id) == 0x205u || (id) == 0x206u || (id) == 0x207u)
_Static_assert(!CUSTOM_DM_PITCH1_ACTIVE ||
               (!CUSTOM_ID_CONFLICTS_GM3510(CUSTOM_DM_PITCH1_ESC_ID) &&
                !CUSTOM_ID_CONFLICTS_GM3510(CUSTOM_DM_PITCH1_MASTER_ID)),
               "DM Pitch1 ID conflicts with GM3510 (0x1FF / 0x205..0x207) on shared CAN bus");
_Static_assert(!CUSTOM_DM_PITCH2_ACTIVE ||
               (!CUSTOM_ID_CONFLICTS_GM3510(CUSTOM_DM_PITCH2_ESC_ID) &&
                !CUSTOM_ID_CONFLICTS_GM3510(CUSTOM_DM_PITCH2_MASTER_ID)),
               "DM Pitch2 ID conflicts with GM3510 (0x1FF / 0x205..0x207) on shared CAN bus");
#endif

#endif /* CUSTOM_CTRL_CONFIG_H */
