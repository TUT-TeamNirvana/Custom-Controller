#ifndef CUSTOM_CTRL_H
#define CUSTOM_CTRL_H

#include "custom_ctrl_config.h"
#include "dm4310.h"
#include <stdbool.h>
#include <stdint.h>

/* ==================== 轴定义（3x GM3510 + 2x DM4310） ==================== */

typedef enum {
    CUSTOM_AXIS_ROLL  = 0,  /* GM3510 #0 -> 默认 ID 1 (0x205) */
    CUSTOM_AXIS_PITCH = 1,  /* GM3510 #1 -> 默认 ID 2 (0x206) */
    CUSTOM_AXIS_YAW   = 2,  /* GM3510 #2 -> 默认 ID 3 (0x207) */
    CUSTOM_AXIS_COUNT = 3
} custom_ctrl_axis_t;

typedef enum {
    CUSTOM_DM_PITCH1 = 0,   /* 达妙 4310 Pitch 1 */
    CUSTOM_DM_PITCH2 = 1,   /* 达妙 4310 Pitch 2 */
    CUSTOM_DM_COUNT  = 2
} custom_dm_axis_t;

typedef enum {
    DM_RT_OFFLINE = 0,
    DM_RT_CONFIG,
    DM_RT_READY,
    DM_RT_ENABLING,
    DM_RT_ENABLED,
    DM_RT_DISABLING,
    DM_RT_FAULT
} custom_dm_state_t;

/* ==================== 5 轴角度返回结构体（供上层代码直接读取） ==================== */

typedef struct {
    /* 兼容原 3 轴 GM3510 字段 */
    float roll_deg;                           /* GM3510 #0 相对零点角度 (度) */
    float pitch_deg;                          /* GM3510 #1 相对零点角度 (度) */
    float yaw_deg;                            /* GM3510 #2 相对零点角度 (度) */
    float roll_rad;                           /* GM3510 #0 相对零点角度 (弧度) */
    float pitch_rad;                          /* GM3510 #1 相对零点角度 (弧度) */
    float yaw_rad;                            /* GM3510 #2 相对零点角度 (弧度) */
    float roll_abs_deg;                       /* GM3510 #0 绝对机械角度 (0..360 度) */
    float pitch_abs_deg;                      /* GM3510 #1 绝对机械角度 (0..360 度) */
    float yaw_abs_deg;                        /* GM3510 #2 绝对机械角度 (0..360 度) */

    /* 统一数组视图：3 颗 GM3510 */
    float gm3510_deg[CUSTOM_AXIS_COUNT];
    float gm3510_rad[CUSTOM_AXIS_COUNT];
    float gm3510_abs_deg[CUSTOM_AXIS_COUNT];
    uint16_t raw_angle[CUSTOM_AXIS_COUNT];    /* 原始编码器值 0..8191 */

    /* 2 颗达妙 4310 Pitch 角度/速度/力矩 */
    float dm_pitch_deg[CUSTOM_DM_COUNT];      /* 相对零点角度 (度) */
    float dm_pitch_rad[CUSTOM_DM_COUNT];      /* 相对零点角度 (弧度) */
    float dm_pitch_abs_deg[CUSTOM_DM_COUNT];  /* 电机原始反馈角度 (度) */
    float dm_pitch_vel[CUSTOM_DM_COUNT];      /* 转速 (rad/s) */
    float dm_pitch_torque[CUSTOM_DM_COUNT];   /* 反馈力矩 (N·m) */

    /* 在线位图：bit0..2=GM3510 #0..2, bit3=DM_PITCH1, bit4=DM_PITCH2 */
    uint8_t online_mask;
    uint8_t status_flags;
    uint32_t timestamp_ms;                    /* 采样时间戳 (HAL_GetTick) */
} custom_ctrl_angles_t;

/* ==================== 运行时结构体（支持调试器 Live Watch 在线改参/观测） ==================== */

typedef struct {
    int32_t active;            /* 1=启用, 0=屏蔽 */
    uint8_t esc_id;            /* GM3510 电调 ID (1..3) */
    int32_t hold_torque;       /* 随动阻力矩电压幅值 (0..voltage_limit) */
    int32_t grav_ff;           /* 常值重力前馈电压 (-grav_limit..+grav_limit) */
    float grav_cos_amp;        /* 动态重力补偿 cos(rel_rad) 系数 */
    float grav_sin_amp;        /* 动态重力补偿 sin(rel_rad) 系数 */
    int32_t angle_sign;        /* 角度输出方向 (+1 或 -1) */
    int32_t torque_thresh;     /* 可选实测 torque_raw 限幅阈值 (0=关闭) */
} custom_axis_setting_t;

typedef struct {
    int32_t active;            /* 1=启用, 0=关闭 */
    uint16_t esc_id;           /* 电机接收 CAN ID */
    uint16_t master_id;        /* 电机反馈 Master ID */
    uint8_t policy;            /* MIT_DAMP / MIT_HOLD / READ_ONLY / GRAV_HOLD */
    float kp;                  /* MIT_HOLD 刚度 */
    float kd;                  /* 拖动时的轻阻尼 (MOVE_KD) */
    float hold_kp;             /* 松手驻停刚度 (GRAV_HOLD) */
    float hold_kd;             /* 松手驻停阻尼 (GRAV_HOLD) */
    float hold_break_rad;      /* 外力突破驻停的位移阈值 (rad) */
    float move_vel_thresh;     /* 外力突破驻停的速度阈值 (rad/s) */
    float stop_vel_thresh;     /* 判定外力消失静止的速度阈值 (rad/s) */
    uint32_t stop_dwell_ms;    /* 静止持续多久后锁止当前位置 (ms) */
    float grav_ff;             /* 常值重力补偿前馈 (N·m) */
    float grav_cos_gain;       /* 余弦重力补偿系数 (N·m) */
    float grav_cos_phase;      /* 余弦重力补偿相位 (rad) */
    float grav_coupled_gain;   /* 串联小臂耦合重力补偿系数 (N·m) */
    float max_torque;          /* 安全力矩软限幅 (N·m) */
    int32_t angle_sign;        /* 角度方向 (+1 或 -1) */
    int32_t soft_limit_enable; /* 1=软限位虚拟墙, 0=关闭 */
    float pos_min_rad;         /* 软限位下界 (rad) */
    float pos_max_rad;         /* 软限位上界 (rad) */
    float soft_limit_kp;       /* 软限位虚拟墙刚度 (N·m/rad) */
    float hold_target_rad;     /* MIT_HOLD 模式下目标相对角度 (rad) */
} custom_dm_setting_t;

typedef struct {
    int32_t enabled;                                   /* 总使能：0=全停，1=运行 */
    int32_t grav_enable;                               /* 重力补偿总开关：1=开启，0=临时关闭对比手感 */
    int32_t voltage_limit;                             /* GM3510 电压输出总限幅 (0..29000) */
    int32_t grav_limit;                                /* GM3510 重力补偿安全限幅 (0..voltage_limit) */
    int32_t selected_axis;                             /* RTT +/- 调参目标: -1=全部3510, 0..2=3510, 3=DM_P1, 4=DM_P2 */
    custom_axis_setting_t axis[CUSTOM_AXIS_COUNT];     /* 3 颗 GM3510 独立参数 */
    custom_dm_setting_t dm[CUSTOM_DM_COUNT];           /* 2 颗 DM4310 Pitch 独立参数 */
} custom_ctrl_setting_t;

/* ==================== 上位机一键命令接口（XR-DAP 写 cmd，固件执行后清 0 并 ack++） ==================== */
#define CUSTOM_HOST_CMD_NONE            0
#define CUSTOM_HOST_CMD_ZERO_ALL        1   /* 全部 5 轴标零 (当前姿态设为 0°) */
#define CUSTOM_HOST_CMD_ZERO_GM0        2   /* GM3510 #0 (Roll) 标零 */
#define CUSTOM_HOST_CMD_ZERO_GM1        3   /* GM3510 #1 (Pitch) 标零 */
#define CUSTOM_HOST_CMD_ZERO_GM2        4   /* GM3510 #2 (Yaw) 标零 */
#define CUSTOM_HOST_CMD_ZERO_DM0        5   /* DM4310 Pitch1 标零 */
#define CUSTOM_HOST_CMD_ZERO_DM1        6   /* DM4310 Pitch2 标零 */
#define CUSTOM_HOST_CMD_CALIB_DM_GRAV   7   /* 一键自动标定 DM4310 双 Pitch 重力补偿 */
#define CUSTOM_HOST_CMD_CLEAR_DM_FAULT  8   /* 清除 DM4310 故障码 (0xFB) */
#define CUSTOM_HOST_CMD_ESTOP           9   /* 一键急停 (GM=0, DM=0xFD) */
#define CUSTOM_HOST_CMD_ENABLE          10  /* 一键使能全部已激活轴 */
#define CUSTOM_HOST_CMD_CLEAR_GRAV_ALL  11  /* 清零全部 5 轴重力补偿参数 */

typedef struct {
    int32_t cmd;               /* 上位机写入 CUSTOM_HOST_CMD_*，固件执行完毕后自动清 0 */
    uint32_t ack;              /* 每执行完一次命令自增 1，供上位机确认完成 */
} custom_ctrl_host_cmd_t;

typedef struct {
    int32_t online;            /* 该轴是否在线 */
    uint16_t raw_angle;        /* 原始机械角度 (0..8191) */
    float abs_deg;             /* 绝对机械角度 (0..360 度) */
    float rel_deg;             /* 相对零点角度 (度，支持多圈) */
    float rel_rad;             /* 相对零点角度 (弧度) */
    int32_t est_rpm;           /* 估算转速 (RPM) */
    int16_t torque_raw;        /* 反馈原始转矩 */
    int32_t torque_filt;       /* 滤波后转矩 */
    int32_t hold_state;        /* 0=静止，1=随动输出阻力矩 */
    int32_t grav_cmd;          /* 当前生效的重力补偿电压输出 */
    int32_t voltage_cmd;       /* 当前下发总电压指令 */
    int64_t total_encoder;     /* 累计编码器计数 */
    int64_t zero_encoder;      /* 当前零点编码器基准 */
} custom_axis_monitor_t;

typedef struct {
    int32_t online;            /* 是否在线 */
    custom_dm_state_t state;   /* 状态机状态 */
    uint8_t status_code;       /* 达妙状态/故障码 (0=失能,1=使能,8..E=故障) */
    int32_t holding;           /* GRAV_HOLD 阶段：0=轻阻尼拖动(MOVE), 1=松手驻停(HOLD) */
    float abs_rad;             /* 电机反馈原始角 (rad) */
    float abs_deg;             /* 电机反馈原始角 (deg) */
    float rel_rad;             /* 相对零点角 (rad) */
    float rel_deg;             /* 相对零点角 (deg) */
    float vel_rad_s;           /* 转速 (rad/s) */
    float torque_nm;           /* 反馈力矩 (N·m) */
    float torque_cmd_nm;       /* 下发重力补偿/虚拟墙前馈力矩 (N·m) */
    float eff_kp;              /* 当前生效 MIT KP */
    float eff_kd;              /* 当前生效 MIT KD */
    int8_t temp_mos;           /* MOS 温度 (°C) */
    int8_t temp_rotor;         /* 线圈温度 (°C) */
    float p_max;               /* 当前生效 PMAX */
    float v_max;               /* 当前生效 VMAX */
    float t_max;               /* 当前生效 TMAX */
    uint32_t rx_count;         /* 累计反馈帧数 */
    uint32_t tx_count;         /* 累计控制帧数 */
} custom_dm_monitor_t;

typedef struct {
    uint8_t online_mask;                               /* bit0..2=GM3510, bit3=DM_P1, bit4=DM_P2 */
    uint32_t tx_can_fail;                              /* GM3510 CAN 发送失败计数 */
    uint32_t tx_dm_fail;                               /* DM4310 CAN 发送失败计数 */
    uint32_t tx_referee_cnt;                           /* USART1 0x0302 已发帧数 */
    uint32_t tx_referee_skip;                          /* USART1 DMA 忙跳过计数 */
    custom_axis_monitor_t axis[CUSTOM_AXIS_COUNT];     /* 3 颗 GM3510 实时监控 */
    custom_dm_monitor_t dm[CUSTOM_DM_COUNT];           /* 2 颗 DM4310 实时监控 */
} custom_ctrl_monitor_t;

extern volatile custom_ctrl_setting_t custom_ctrl_cfg;
extern volatile custom_ctrl_monitor_t custom_ctrl_mon;
extern volatile custom_ctrl_host_cmd_t custom_ctrl_host_cmd;

/* ==================== 主控制与角度返回 API ==================== */

void CustomCtrl_Init(void);
void CustomCtrl_Update(uint32_t now);

/* 返回 5 轴完整角度结构体（原子拷贝） */
void CustomCtrl_GetAngles(custom_ctrl_angles_t *out);

/* GM3510 单轴角度接口 */
float CustomCtrl_GetAxisAngleDeg(custom_ctrl_axis_t axis);
float CustomCtrl_GetAxisAngleRad(custom_ctrl_axis_t axis);
float CustomCtrl_GetAxisAbsAngleDeg(custom_ctrl_axis_t axis);
uint16_t CustomCtrl_GetAxisRawAngle(custom_ctrl_axis_t axis);

/* DM4310 Pitch 单轴角度接口 */
float CustomCtrl_GetDmAngleDeg(custom_dm_axis_t axis);
float CustomCtrl_GetDmAngleRad(custom_dm_axis_t axis);
float CustomCtrl_GetDmAbsAngleDeg(custom_dm_axis_t axis);

/* 零点标定、在线重力补偿标定与故障清除接口 */
void CustomCtrl_ZeroAxis(custom_ctrl_axis_t axis);
void CustomCtrl_ZeroDmPitch(custom_dm_axis_t axis);
void CustomCtrl_ZeroAllAxes(void);
void CustomCtrl_CalibrateDmGravity(void);
void CustomCtrl_ClearDmFaults(void);

/* 轴名称字符串 */
const char *CustomCtrl_AxisName(custom_ctrl_axis_t axis);
const char *CustomCtrl_DmAxisName(custom_dm_axis_t axis);

#endif /* CUSTOM_CTRL_H */
