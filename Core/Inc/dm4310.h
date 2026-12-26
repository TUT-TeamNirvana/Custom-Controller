#ifndef DM4310_H
#define DM4310_H

#include <stdbool.h>
#include <stdint.h>

/* ==================== 达妙 DM-J4310 CAN 协议常量 ==================== */

/* 服务帧固定 CAN 标准 ID */
#define DM_SERVICE_STD_ID       0x7FFu
#define DM4310_ID_AUTO          0xFFFFu

/* 0x7FF 服务帧操作码 */
#define DM_OP_READ_REG          0x33u   /* 读寄存器 */
#define DM_OP_WRITE_REG         0x55u   /* 写寄存器（RAM） */
#define DM_OP_SAVE_FLASH        0xAAu   /* 保存全部参数到 Flash */
#define DM_OP_POLL_STATUS       0xCCu   /* 刷新/查询一帧电机状态反馈 */

/* 常用寄存器地址（达妙官方参数表） */
#define DM_REG_MST_ID           0x07u   /* 反馈 Master ID (uint32) */
#define DM_REG_ESC_ID           0x08u   /* 接收 CAN ID / ESC_ID (uint32) */
#define DM_REG_TIMEOUT          0x09u   /* 通信超时报警值 (uint32) */
#define DM_REG_CTRL_MODE        0x0Au   /* 控制模式: 1=MIT, 2=POS_VEL, 3=VEL, 4=FORCE_POS */
#define DM_REG_PMAX             0x15u   /* 位置映射上限 PMAX (float, rad) */
#define DM_REG_VMAX             0x16u   /* 速度映射上限 VMAX (float, rad/s) */
#define DM_REG_TMAX             0x17u   /* 扭矩映射上限 TMAX (float, N·m) */

/* 特殊控制指令（DATA[0..6]=0xFF, DATA[7]=cmd） */
#define DM_CMD_CLEAR_ERR        0xFBu
#define DM_CMD_ENABLE           0xFCu
#define DM_CMD_DISABLE          0xFDu
#define DM_CMD_SAVE_ZERO        0xFEu

/* 达妙寄存器 CTRL_MODE 枚举 */
#define DM_REG_MODE_MIT         1u
#define DM_REG_MODE_POS_VEL     2u
#define DM_REG_MODE_VEL         3u
#define DM_REG_MODE_FORCE_POS   4u

/* ==================== MIT 量程与反馈结构体 ==================== */

typedef struct {
    float p_max;    /* rad */
    float v_max;    /* rad/s */
    float t_max;    /* N·m */
    float kp_max;
    float kd_max;
} dm4310_limits_t;

typedef struct {
    float pos;          /* 机械位置 (rad) */
    float vel;          /* 机械转速 (rad/s) */
    float torque;       /* 反馈力矩 (N·m) */
    int8_t temp_mos;    /* MOS 温度 (°C) */
    int8_t temp_rotor;  /* 线圈/转子温度 (°C) */
    uint8_t status;     /* 状态码: 0=失能 1=使能 8..E=故障 */
    uint8_t esc_id_low; /* DATA[0] 低 4 位 */
} dm4310_feedback_t;

/* ==================== 达妙 0x7FF 服务帧直接接口（预留供外部/调试调用） ==================== */

bool DM4310_ServiceSendRaw(uint8_t bus, uint16_t esc_id, uint8_t op, uint8_t reg,
                           const uint8_t payload[4], uint8_t dlc);
bool DM4310_ServiceReadReg(uint8_t bus, uint16_t esc_id, uint8_t reg);
bool DM4310_ServiceWriteU32(uint8_t bus, uint16_t esc_id, uint8_t reg, uint32_t val);
bool DM4310_ServiceWriteFloat(uint8_t bus, uint16_t esc_id, uint8_t reg, float val);
bool DM4310_ServiceSaveFlash(uint8_t bus, uint16_t esc_id);
bool DM4310_ServicePollStatus(uint8_t bus, uint16_t esc_id, bool padded_8b);

/* ==================== 特殊指令与 MIT 编解码接口 ==================== */

bool DM4310_SendSpecial(uint8_t bus, uint16_t esc_id, uint8_t cmd);
bool DM4310_SendEnable(uint8_t bus, uint16_t esc_id);
bool DM4310_SendDisable(uint8_t bus, uint16_t esc_id);
bool DM4310_SendSaveZero(uint8_t bus, uint16_t esc_id);
bool DM4310_SendClearErr(uint8_t bus, uint16_t esc_id);

void DM4310_PackMIT(uint8_t data[8], const dm4310_limits_t *lim,
                    float pos, float vel, float kp, float kd, float torque);
bool DM4310_SendMIT(uint8_t bus, uint16_t esc_id, const dm4310_limits_t *lim,
                    float pos, float vel, float kp, float kd, float torque);
void DM4310_UnpackFeedback(const uint8_t data[8], const dm4310_limits_t *lim,
                           dm4310_feedback_t *fb);

const char *DM4310_ErrStr(uint8_t status);
const char *DM4310_ModeStr(uint8_t ctrl_mode);

/* ==================== 达妙服务帧工具状态机（扫描 / 改 ID 存 Flash / 标零） ==================== */

#define DM4310_SCAN_MAX_MOTORS  16u

typedef enum {
    DM_TOOL_NONE = 0,
    DM_TOOL_SCAN,       /* 全范围只读扫描 0x000..0x7FE */
    DM_TOOL_REPROG,     /* 单电机未知/已知 ID 修改 + 写 Flash + 校验 */
    DM_TOOL_ZERO        /* 单电机/指定 ID 标零 (0xFE) + 校验 */
} dm4310_tool_kind_t;

typedef enum {
    DM_TOOL_ST_IDLE = 0,
    DM_TOOL_ST_RUNNING,
    DM_TOOL_ST_DONE,
    DM_TOOL_ST_ALREADY_OK,
    DM_TOOL_ST_ERROR
} dm4310_tool_status_t;

typedef struct {
    uint16_t old_esc_id;        /* DM4310_ID_AUTO(0xFFFF) = 全扫未知 ID；<0x7FF = 指定旧 ID */
    uint16_t new_esc_id;        /* 目标 ESC_ID (< 0x7FF) */
    uint16_t new_master_id;     /* 目标 MST_ID (< 0x7FF, != new_esc_id) */
    uint8_t  new_ctrl_mode;     /* 目标控制模式 (1=MIT) */
    bool     write_limits;      /* true = 同时写入 PMAX/VMAX/TMAX */
    float    p_max;
    float    v_max;
    float    t_max;
} dm4310_reprog_req_t;

typedef struct {
    uint16_t esc_id;
    uint16_t master_id;
    uint16_t rx_header_id;
    uint8_t  ctrl_mode;
    bool     mode_ok;
    bool     mst_ok;
    bool     pmax_ok;
    bool     vmax_ok;
    bool     tmax_ok;
    float    p_max;
    float    v_max;
    float    t_max;
} dm4310_scan_entry_t;

typedef struct {
    dm4310_tool_status_t status;
    uint8_t  found_count;
    uint32_t any_rx_count;
    uint32_t last_rx_id;
    dm4310_scan_entry_t motors[DM4310_SCAN_MAX_MOTORS];
} dm4310_scan_info_t;

typedef struct {
    dm4310_tool_status_t status;
    uint16_t found_count;
    uint16_t old_esc_id;
    uint16_t old_master_id;
    uint16_t active_esc_id;
    uint16_t verified_esc_id;
    uint16_t verified_master_id;
    uint8_t  verified_mode;
    bool     flash_saved;
    bool     flash_acked;
} dm4310_reprog_info_t;

typedef struct {
    dm4310_tool_status_t status;
    uint16_t found_count;
    uint16_t esc_id;
    uint16_t master_id;
    float    p_max;
    float    pos_before_rad;
    float    pos_after_rad;
    bool     has_before_pos;
    bool     has_after_pos;
    bool     zero_sent;
} dm4310_zero_info_t;

void DM4310_ToolStartScan(uint8_t bus, uint32_t now);
void DM4310_ToolStartReprog(uint8_t bus, const dm4310_reprog_req_t *req, uint32_t now);
void DM4310_ToolStartZero(uint8_t bus, uint16_t target_esc_id, uint32_t now);
void DM4310_ToolStop(void);

bool DM4310_ToolIsActive(void);
dm4310_tool_kind_t DM4310_ToolGetKind(void);
void DM4310_ToolUpdate(uint32_t now);
void DM4310_ToolOnRx(uint8_t bus, uint16_t std_id, uint8_t dlc,
                     const uint8_t data[8], uint32_t now);

bool DM4310_ToolGetScanInfo(dm4310_scan_info_t *out);
bool DM4310_ToolGetReprogInfo(dm4310_reprog_info_t *out);
bool DM4310_ToolGetZeroInfo(dm4310_zero_info_t *out);

#endif /* DM4310_H */
