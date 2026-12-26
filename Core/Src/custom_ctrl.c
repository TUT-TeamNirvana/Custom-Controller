#include "custom_ctrl.h"
#include "bsp_can.h"
#include "usart.h"
#include "stm32f4xx_it.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include <string.h>

#define CUSTOM_PI_F           3.14159265358979323846f
#define CUSTOM_RAD_TO_DEG     (180.0f / CUSTOM_PI_F)
#define CUSTOM_ENC_TO_DEG     (360.0f / (float)GM3510_ENCODER_COUNTS)
#define CUSTOM_ENC_TO_RAD     ((2.0f * CUSTOM_PI_F) / (float)GM3510_ENCODER_COUNTS)

/* 裁判系统自定义控制器协议常量 (0x0302, 30B payload -> 39B 整帧) */
#define REFEREE_SOF           0xA5u
#define REFEREE_CMD_CUSTOM    0x0302u
#define REFEREE_PAYLOAD_LEN   30u
#define REFEREE_FRAME_LEN     (5u + 2u + REFEREE_PAYLOAD_LEN + 2u)

#define CUSTOM_TOOL_COMPILE_LOCKED \
    ((CUSTOM_DM_SCAN_ENABLE != 0) || (CUSTOM_DM_REPROG_ENABLE != 0) || (CUSTOM_DM_ZERO_ENABLE != 0))

volatile custom_ctrl_setting_t custom_ctrl_cfg = {
    .enabled       = 0,
    .grav_enable   = 1,
    .voltage_limit = CUSTOM_GM3510_VOLTAGE_LIMIT,
    .grav_limit    = CUSTOM_GM3510_GRAV_LIMIT,
    .selected_axis = -1,
    .axis = {
        [CUSTOM_AXIS_ROLL] = {
            .active        = CUSTOM_GM3510_0_ACTIVE,
            .esc_id        = CUSTOM_GM3510_0_ID,
            .hold_torque   = CUSTOM_GM3510_0_HOLD_TORQUE,
            .grav_ff       = CUSTOM_GM3510_0_GRAV_FF,
            .grav_cos_amp  = CUSTOM_GM3510_0_GRAV_COS_AMP,
            .grav_sin_amp  = CUSTOM_GM3510_0_GRAV_SIN_AMP,
            .angle_sign    = CUSTOM_GM3510_0_ANGLE_SIGN,
            .torque_thresh = CUSTOM_GM3510_HOLD_TORQUE_THRESH
        },
        [CUSTOM_AXIS_PITCH] = {
            .active        = CUSTOM_GM3510_1_ACTIVE,
            .esc_id        = CUSTOM_GM3510_1_ID,
            .hold_torque   = CUSTOM_GM3510_1_HOLD_TORQUE,
            .grav_ff       = CUSTOM_GM3510_1_GRAV_FF,
            .grav_cos_amp  = CUSTOM_GM3510_1_GRAV_COS_AMP,
            .grav_sin_amp  = CUSTOM_GM3510_1_GRAV_SIN_AMP,
            .angle_sign    = CUSTOM_GM3510_1_ANGLE_SIGN,
            .torque_thresh = CUSTOM_GM3510_HOLD_TORQUE_THRESH
        },
        [CUSTOM_AXIS_YAW] = {
            .active        = CUSTOM_GM3510_2_ACTIVE,
            .esc_id        = CUSTOM_GM3510_2_ID,
            .hold_torque   = CUSTOM_GM3510_2_HOLD_TORQUE,
            .grav_ff       = CUSTOM_GM3510_2_GRAV_FF,
            .grav_cos_amp  = CUSTOM_GM3510_2_GRAV_COS_AMP,
            .grav_sin_amp  = CUSTOM_GM3510_2_GRAV_SIN_AMP,
            .angle_sign    = CUSTOM_GM3510_2_ANGLE_SIGN,
            .torque_thresh = CUSTOM_GM3510_HOLD_TORQUE_THRESH
        }
    },
    .dm = {
        [CUSTOM_DM_PITCH1] = {
            .active            = CUSTOM_DM_PITCH1_ACTIVE,
            .esc_id            = CUSTOM_DM_PITCH1_ESC_ID,
            .master_id         = CUSTOM_DM_PITCH1_MASTER_ID,
            .policy            = CUSTOM_DM_PITCH1_POLICY,
            .kp                = CUSTOM_DM_PITCH1_KP,
            .kd                = CUSTOM_DM_PITCH1_KD,
            .hold_kp           = CUSTOM_DM_PITCH1_HOLD_KP,
            .hold_kd           = CUSTOM_DM_PITCH1_HOLD_KD,
            .hold_break_rad    = CUSTOM_DM_PITCH1_BREAK_RAD,
            .move_vel_thresh   = CUSTOM_DM_PITCH1_MOVE_VEL_THRESH,
            .stop_vel_thresh   = CUSTOM_DM_PITCH1_STOP_VEL_THRESH,
            .stop_dwell_ms     = CUSTOM_DM_PITCH1_STOP_DWELL_MS,
            .grav_ff           = CUSTOM_DM_PITCH1_GRAV_FF,
            .grav_cos_gain     = CUSTOM_DM_PITCH1_GRAV_COS_GAIN,
            .grav_cos_phase    = CUSTOM_DM_PITCH1_GRAV_COS_PHASE,
            .grav_coupled_gain = CUSTOM_DM_PITCH1_GRAV_COUPLED_GAIN,
            .max_torque        = CUSTOM_DM_PITCH1_MAX_TORQUE,
            .angle_sign        = CUSTOM_DM_PITCH1_ANGLE_SIGN,
            .soft_limit_enable = CUSTOM_DM_PITCH1_SOFT_LIMIT_ENABLE,
            .pos_min_rad       = CUSTOM_DM_PITCH1_POS_MIN_RAD,
            .pos_max_rad       = CUSTOM_DM_PITCH1_POS_MAX_RAD,
            .soft_limit_kp     = CUSTOM_DM_PITCH1_SOFT_LIMIT_KP,
            .hold_target_rad   = 0.0f
        },
        [CUSTOM_DM_PITCH2] = {
            .active            = CUSTOM_DM_PITCH2_ACTIVE,
            .esc_id            = CUSTOM_DM_PITCH2_ESC_ID,
            .master_id         = CUSTOM_DM_PITCH2_MASTER_ID,
            .policy            = CUSTOM_DM_PITCH2_POLICY,
            .kp                = CUSTOM_DM_PITCH2_KP,
            .kd                = CUSTOM_DM_PITCH2_KD,
            .hold_kp           = CUSTOM_DM_PITCH2_HOLD_KP,
            .hold_kd           = CUSTOM_DM_PITCH2_HOLD_KD,
            .hold_break_rad    = CUSTOM_DM_PITCH2_BREAK_RAD,
            .move_vel_thresh   = CUSTOM_DM_PITCH2_MOVE_VEL_THRESH,
            .stop_vel_thresh   = CUSTOM_DM_PITCH2_STOP_VEL_THRESH,
            .stop_dwell_ms     = CUSTOM_DM_PITCH2_STOP_DWELL_MS,
            .grav_ff           = CUSTOM_DM_PITCH2_GRAV_FF,
            .grav_cos_gain     = CUSTOM_DM_PITCH2_GRAV_COS_GAIN,
            .grav_cos_phase    = CUSTOM_DM_PITCH2_GRAV_COS_PHASE,
            .grav_coupled_gain = CUSTOM_DM_PITCH2_GRAV_COUPLED_GAIN,
            .max_torque        = CUSTOM_DM_PITCH2_MAX_TORQUE,
            .angle_sign        = CUSTOM_DM_PITCH2_ANGLE_SIGN,
            .soft_limit_enable = CUSTOM_DM_PITCH2_SOFT_LIMIT_ENABLE,
            .pos_min_rad       = CUSTOM_DM_PITCH2_POS_MIN_RAD,
            .pos_max_rad       = CUSTOM_DM_PITCH2_POS_MAX_RAD,
            .soft_limit_kp     = CUSTOM_DM_PITCH2_SOFT_LIMIT_KP,
            .hold_target_rad   = 0.0f
        }
    }
};

volatile custom_ctrl_monitor_t custom_ctrl_mon;
volatile custom_ctrl_host_cmd_t custom_ctrl_host_cmd;

/* GM3510 内部运行状态 */
typedef struct {
    int hold_valid;
    uint32_t hold_epoch;
    int64_t enc_ring[CUSTOM_GM3510_VEL_WIN_MS];
    uint32_t ms_ring[CUSTOM_GM3510_VEL_WIN_MS];
    uint8_t ring_idx;
    float out_filt;
    float torque_scale;
    int32_t hold_state;

    int spd_valid;
    uint32_t spd_epoch;
    int64_t spd_enc;
    uint32_t spd_ms;
    float rpm_filt;
    float trq_filt;

    int zero_valid;
    uint32_t zero_epoch;
    int64_t zero_encoder;
} gm_runtime_t;

/* DM4310 内部运行状态（ISR 与主循环通过 PRIMASK 临界区同步） */
typedef struct {
    dm4310_limits_t lim;

    /* ISR 写入区 */
    volatile bool has_rx;
    volatile uint32_t last_rx_ms;
    volatile uint32_t rx_count;
    dm4310_feedback_t fb;

    volatile uint8_t awaiting_reg;
    volatile bool reg_reply_ok;
    volatile uint32_t reg_reply_val;

    /* 主循环状态机区 */
    custom_dm_state_t state;
    bool limits_synced;
    uint8_t cfg_step;
    uint8_t cfg_retries;
    uint8_t disable_cnt;
    bool poll_padded;
    uint32_t state_ms;
    uint32_t poll_ms;
    uint32_t ctrl_ms;
    uint32_t tx_count;
    float zero_rad;
    float last_torque_cmd;
    float last_eff_kp;
    float last_eff_kd;

    /* GRAV_HOLD 随动驻停状态（0=轻阻尼拖动, 1=松手驻停） */
    int32_t holding;
    float anchor_pos;
    float hold_blend;
    uint32_t stop_timer_ms;
} dm_runtime_t;

static gm_runtime_t gm_rt[CUSTOM_AXIS_COUNT];
static dm_runtime_t dm_rt[CUSTOM_DM_COUNT];
static custom_ctrl_angles_t latest_angles;

static uint32_t boot_ms;
static uint32_t last_update_ms;
static uint32_t last_log_ms;
static uint32_t last_referee_tx_ms;
static int boot_pending = CUSTOM_CTRL_AUTO_START;
static uint8_t referee_tx_buf[REFEREE_FRAME_LEN];
static uint8_t referee_seq;

static const float k_dm_zero_defaults[CUSTOM_DM_COUNT] = {
    CUSTOM_DM_PITCH1_ZERO_OFFSET_RAD,
    CUSTOM_DM_PITCH2_ZERO_OFFSET_RAD
};

static const uint8_t k_dm_limit_regs[3] = {
    DM_REG_PMAX, DM_REG_VMAX, DM_REG_TMAX
};

static float clampf(float x, float limit)
{
    if (!isfinite(x)) return 0.0f;
    if (x > limit) return limit;
    if (x < -limit) return -limit;
    return x;
}

static float clamp_range(float x, float lo, float hi)
{
    if (!isfinite(x)) return lo;
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char *CustomCtrl_AxisName(custom_ctrl_axis_t axis)
{
    switch (axis) {
    case CUSTOM_AXIS_ROLL:  return "GM1(ROLL)";
    case CUSTOM_AXIS_PITCH: return "GM2(PITCH)";
    case CUSTOM_AXIS_YAW:   return "GM3(YAW)";
    default:                return "ALL_GM";
    }
}

const char *CustomCtrl_DmAxisName(custom_dm_axis_t axis)
{
    switch (axis) {
    case CUSTOM_DM_PITCH1: return "DM_P1";
    case CUSTOM_DM_PITCH2: return "DM_P2";
    default:               return "DM";
    }
}

static const char *dm_state_str(custom_dm_state_t st)
{
    switch (st) {
    case DM_RT_OFFLINE:   return "OFF";
    case DM_RT_CONFIG:    return "CFG";
    case DM_RT_READY:     return "RDY";
    case DM_RT_ENABLING:  return "ENG";
    case DM_RT_ENABLED:   return "RUN";
    case DM_RT_DISABLING: return "DIS";
    case DM_RT_FAULT:     return "FLT";
    default:              return "?";
    }
}

/* DJI 裁判系统标准 CRC8（poly=0x31 反射 0x8C, init=0xFF） */
static uint8_t dji_crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0xFFu;
    for (uint32_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            if (crc & 0x01u) {
                crc = (uint8_t)((crc >> 1) ^ 0x8Cu);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* DJI 裁判系统标准 CRC16（MCRF4XX, poly=0x1021 反射 0x8408, init=0xFFFF） */
static uint16_t dji_crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0u; i < len; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            if (crc & 0x0001u) {
                crc = (uint16_t)((crc >> 1) ^ 0x8408u);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ==================== 达妙 CAN RX 中断回调 ==================== */

static void dm_can_rx_callback(uint8_t bus, uint16_t std_id, uint8_t dlc,
                               const uint8_t data[8], uint32_t now_ms)
{
    /* 若服务帧工具正在运行，优先将对应总线的帧交给扫描/改 ID/标零状态机 */
    if (DM4310_ToolIsActive()) {
        DM4310_ToolOnRx(bus, std_id, dlc, data, now_ms);
        return;
    }

    if (bus != CUSTOM_DM_CAN_BUS || dlc != 8u) {
        return;
    }

    /* 1) 若某颗 4310 正在等待 0x33 寄存器读回，先精确匹配该寄存器回包 */
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        dm_runtime_t *rt = &dm_rt[i];
        if (!custom_ctrl_cfg.dm[i].active || rt->awaiting_reg == 0u) {
            continue;
        }
        if (data[2] == DM_OP_READ_REG) {
            const uint16_t esc = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
            if (esc == custom_ctrl_cfg.dm[i].esc_id &&
                (std_id == custom_ctrl_cfg.dm[i].master_id || std_id == 0u) &&
                data[3] == rt->awaiting_reg) {
                rt->reg_reply_val = read_u32_le(data + 4);
                rt->reg_reply_ok = true;
                rt->awaiting_reg = 0u;
                return;
            }
        }
    }

    /* 2) 正常 MIT / 0xCC 状态反馈帧解析 */
    const uint8_t esc_low = (uint8_t)(data[0] & 0x0Fu);
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        if (!custom_ctrl_cfg.dm[i].active) {
            continue;
        }
        const uint16_t cfg_esc = custom_ctrl_cfg.dm[i].esc_id;
        const uint16_t cfg_mst = custom_ctrl_cfg.dm[i].master_id;
        if ((std_id == cfg_mst || std_id == 0u) && ((cfg_esc & 0x0Fu) == esc_low)) {
            dm_runtime_t *rt = &dm_rt[i];
            DM4310_UnpackFeedback(data, &rt->lim, &rt->fb);
            rt->last_rx_ms = now_ms;
            rt->rx_count++;
            rt->has_rx = true;
            return;
        }
    }
}

/* ==================== GM3510 辅助与零点/读取 API ==================== */

static void reset_gm_hold(gm_runtime_t *rt)
{
    rt->hold_valid = 0;
    rt->ring_idx = 0u;
    rt->out_filt = 0.0f;
    rt->torque_scale = 1.0f;
    rt->hold_state = 0;
}

static void reset_gm_speed(gm_runtime_t *rt)
{
    rt->spd_valid = 0;
    rt->rpm_filt = 0.0f;
    rt->trq_filt = 0.0f;
}

static void reset_all_gm_controllers(void)
{
    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        reset_gm_hold(&gm_rt[i]);
    }
}

static uint8_t gm_slot_from_axis(unsigned axis)
{
    const uint8_t id = custom_ctrl_cfg.axis[axis].esc_id;
    if (id >= 1u && id <= GM3510_MAX_MOTOR_COUNT) {
        return (uint8_t)(id - 1u);
    }
    return (uint8_t)(axis % GM3510_MAX_MOTOR_COUNT);
}

void CustomCtrl_ZeroAxis(custom_ctrl_axis_t axis)
{
    if ((unsigned)axis >= CUSTOM_AXIS_COUNT) {
        return;
    }
    const uint8_t slot = gm_slot_from_axis((unsigned)axis);
    gm3510_measure_t fb;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    fb = gm3510_motors[slot];
    __set_PRIMASK(primask);

    gm_rt[axis].zero_valid   = (fb.msg_cnt != 0u) ? 1 : 0;
    gm_rt[axis].zero_epoch   = fb.position_epoch;
    gm_rt[axis].zero_encoder = fb.total_encoder;
}

void CustomCtrl_ZeroDmPitch(custom_dm_axis_t axis)
{
    if ((unsigned)axis >= CUSTOM_DM_COUNT) {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool has = dm_rt[axis].has_rx;
    const float pos = dm_rt[axis].fb.pos;
    __set_PRIMASK(primask);

    if (has) {
        dm_rt[axis].zero_rad = pos;
        custom_ctrl_cfg.dm[axis].hold_target_rad = 0.0f;
    }
}

void CustomCtrl_ZeroAllAxes(void)
{
    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        CustomCtrl_ZeroAxis((custom_ctrl_axis_t)i);
    }
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        CustomCtrl_ZeroDmPitch((custom_dm_axis_t)i);
    }
    SEGGER_RTT_WriteString(0, "INFO: Zeroed all 5 axes (3x GM3510 + 2x DM4310 Pitch) to 0.0 deg\r\n");
}

void CustomCtrl_CalibrateDmGravity(void)
{
    /* 以当前驻停实测力矩反推重力补偿余弦增益（建议在连杆接近水平、静止驻停状态下按 'g'） */
    const float th1 = custom_ctrl_mon.dm[CUSTOM_DM_PITCH1].rel_rad;
    const float th2 = custom_ctrl_mon.dm[CUSTOM_DM_PITCH2].rel_rad;
    const float th2_world = CUSTOM_DM_GRAV_COUPLED ? (th1 + th2) : th2;

    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        if (!custom_ctrl_cfg.dm[i].active || !custom_ctrl_mon.dm[i].online ||
            custom_ctrl_mon.dm[i].state != DM_RT_ENABLED) {
            continue;
        }
        const float sign = (custom_ctrl_cfg.dm[i].angle_sign < 0) ? -1.0f : 1.0f;
        const float angle = (i == CUSTOM_DM_PITCH1) ? th1 : th2_world;
        const float c = cosf(angle + custom_ctrl_cfg.dm[i].grav_cos_phase);
        const float meas_user_tau = sign * custom_ctrl_mon.dm[i].torque_nm;
        const float lim = custom_ctrl_cfg.dm[i].max_torque * 0.85f;

        if (fabsf(c) >= 0.30f) {
            const float gain = clampf(meas_user_tau / c, lim);
            custom_ctrl_cfg.dm[i].grav_cos_gain = gain;
            SEGGER_RTT_printf(0,
                "INFO: GravCalib %s -> grav_cos_gain_x100=%d (cos_x100=%d, meas_tau_x100=%d)\r\n",
                CustomCtrl_DmAxisName((custom_dm_axis_t)i),
                (int)lroundf(gain * 100.0f),
                (int)lroundf(c * 100.0f),
                (int)lroundf(meas_user_tau * 100.0f));
        } else {
            const float ff = clampf(meas_user_tau, lim);
            custom_ctrl_cfg.dm[i].grav_ff = ff;
            SEGGER_RTT_printf(0,
                "INFO: GravCalib %s (near vertical cos_x100=%d) -> grav_ff_x100=%d\r\n",
                CustomCtrl_DmAxisName((custom_dm_axis_t)i),
                (int)lroundf(c * 100.0f),
                (int)lroundf(ff * 100.0f));
        }
    }
}

void CustomCtrl_ClearDmFaults(void)
{
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        if (!custom_ctrl_cfg.dm[i].active) {
            continue;
        }
        (void)DM4310_SendClearErr(CUSTOM_DM_CAN_BUS, custom_ctrl_cfg.dm[i].esc_id);
        dm_rt[i].state = dm_rt[i].has_rx ? DM_RT_READY : DM_RT_OFFLINE;
        dm_rt[i].state_ms = HAL_GetTick();
    }
    SEGGER_RTT_WriteString(0, "INFO: Sent 0xFB clear-error to active DM4310 motors\r\n");
}

void CustomCtrl_GetAngles(custom_ctrl_angles_t *out)
{
    if (out == NULL) {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = latest_angles;
    __set_PRIMASK(primask);
}

float CustomCtrl_GetAxisAngleDeg(custom_ctrl_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_AXIS_COUNT) ? custom_ctrl_mon.axis[axis].rel_deg : 0.0f;
}

float CustomCtrl_GetAxisAngleRad(custom_ctrl_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_AXIS_COUNT) ? custom_ctrl_mon.axis[axis].rel_rad : 0.0f;
}

float CustomCtrl_GetAxisAbsAngleDeg(custom_ctrl_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_AXIS_COUNT) ? custom_ctrl_mon.axis[axis].abs_deg : 0.0f;
}

uint16_t CustomCtrl_GetAxisRawAngle(custom_ctrl_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_AXIS_COUNT) ? custom_ctrl_mon.axis[axis].raw_angle : 0u;
}

float CustomCtrl_GetDmAngleDeg(custom_dm_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_DM_COUNT) ? custom_ctrl_mon.dm[axis].rel_deg : 0.0f;
}

float CustomCtrl_GetDmAngleRad(custom_dm_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_DM_COUNT) ? custom_ctrl_mon.dm[axis].rel_rad : 0.0f;
}

float CustomCtrl_GetDmAbsAngleDeg(custom_dm_axis_t axis)
{
    return ((unsigned)axis < CUSTOM_DM_COUNT) ? custom_ctrl_mon.dm[axis].abs_deg : 0.0f;
}

/* ==================== RTT 帮助与按键交互 ==================== */

static void print_help(void)
{
    SEGGER_RTT_WriteString(0,
        "\r\n=== C-Board 5-Axis Custom Controller (3x GM3510 + 2x DM4310 Pitch) ===\r\n"
        "Keys:\r\n"
        "  d: enable / disable all 5 axes\r\n"
        "  z: software zero all 5 axes (current pose = 0.0 deg)\r\n"
        "  g: auto-calibrate DM Pitch gravity cos_gain from current holding torque\r\n"
        "  0..5: select axis (0=ALL_GM, 1..3=GM3510, 4=DM_P1, 5=DM_P2)\r\n"
        "  + / -: tune GM hold_torque (+/-300) or DM move_kd (+/-0.02)\r\n"
        "  [ / ]: tune selected DM grav_cos_gain (+/-0.05 Nm)\r\n"
        "  c: clear DM4310 faults (0xFB)\r\n"
        "  s: [disabled] run DM 0x7FF read-only ID scan (0x000..0x7FE)\r\n"
        "  p: [disabled] run DM 0x7FF single-motor reprog ID -> Flash\r\n"
        "  q: exit runtime scan/reprog tool\r\n"
        "  x / space: EMERGENCY STOP (GM=0, DM=0xFD disable)\r\n"
        "  h: help\r\n");
    SEGGER_RTT_printf(0,
        "GM3510 (CAN%u): ID=%u/%u/%u cmd=0x1FF fb=0x205..0x207\r\n"
        "DM4310 (CAN%u): P1(en=%d id=0x%03x/0x%03x) P2(en=%d id=0x%03x/0x%03x) svc=0x7FF\r\n",
        (unsigned)CUSTOM_GM3510_CAN_BUS,
        (unsigned)custom_ctrl_cfg.axis[0].esc_id,
        (unsigned)custom_ctrl_cfg.axis[1].esc_id,
        (unsigned)custom_ctrl_cfg.axis[2].esc_id,
        (unsigned)CUSTOM_DM_CAN_BUS,
        (int)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH1].active,
        (unsigned)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH1].esc_id,
        (unsigned)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH1].master_id,
        (int)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH2].active,
        (unsigned)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH2].esc_id,
        (unsigned)custom_ctrl_cfg.dm[CUSTOM_DM_PITCH2].master_id);
}

static void emergency_stop(void)
{
    boot_pending = 0;
    custom_ctrl_cfg.enabled = 0;
    reset_all_gm_controllers();

    int16_t zeros[GM3510_MAX_MOTOR_COUNT] = {0, 0, 0};
    (void)GM3510_SendVoltages(CAN_GetHandle(CUSTOM_GM3510_CAN_BUS), zeros);

    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        if (custom_ctrl_cfg.dm[i].active) {
            (void)DM4310_SendDisable(CUSTOM_DM_CAN_BUS, custom_ctrl_cfg.dm[i].esc_id);
            if (dm_rt[i].state == DM_RT_ENABLED || dm_rt[i].state == DM_RT_ENABLING) {
                dm_rt[i].state = DM_RT_DISABLING;
                dm_rt[i].disable_cnt = 1u;
                dm_rt[i].state_ms = HAL_GetTick();
            }
        }
    }
    SEGGER_RTT_WriteString(0, "INFO: EMERGENCY STOP (all 3x GM3510=0, 2x DM4310=0xFD)\r\n");
}

static void adjust_selected_gain(int dir)
{
    const int32_t sel = custom_ctrl_cfg.selected_axis;
    if (sel >= 3 && sel < (int32_t)(3 + CUSTOM_DM_COUNT)) {
        const unsigned dm_idx = (unsigned)(sel - 3);
        float next_kd = custom_ctrl_cfg.dm[dm_idx].kd + (dir > 0 ? 0.02f : -0.02f);
        next_kd = clamp_range(next_kd, 0.0f, CUSTOM_DM4310_KD_MAX);
        custom_ctrl_cfg.dm[dm_idx].kd = next_kd;
        SEGGER_RTT_printf(0, "INFO: %s move_kd_x100=%d (hold_kp_x10=%d hold_kd_x100=%d)\r\n",
                          CustomCtrl_DmAxisName((custom_dm_axis_t)dm_idx),
                          (int)lroundf(next_kd * 100.0f),
                          (int)lroundf(custom_ctrl_cfg.dm[dm_idx].hold_kp * 10.0f),
                          (int)lroundf(custom_ctrl_cfg.dm[dm_idx].hold_kd * 100.0f));
        return;
    }

    const int32_t v_lim = custom_ctrl_cfg.voltage_limit;
    const int32_t delta = (dir > 0) ? 300 : -300;
    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        if (sel != -1 && sel != (int32_t)i) {
            continue;
        }
        int32_t next = custom_ctrl_cfg.axis[i].hold_torque + delta;
        if (next < 0) next = 0;
        if (next > v_lim) next = v_lim;
        custom_ctrl_cfg.axis[i].hold_torque = next;
    }

    SEGGER_RTT_printf(0, "INFO: GM hold_torque [%u]=%d [%u]=%d [%u]=%d\r\n",
                      (unsigned)custom_ctrl_cfg.axis[0].esc_id, (int)custom_ctrl_cfg.axis[0].hold_torque,
                      (unsigned)custom_ctrl_cfg.axis[1].esc_id, (int)custom_ctrl_cfg.axis[1].hold_torque,
                      (unsigned)custom_ctrl_cfg.axis[2].esc_id, (int)custom_ctrl_cfg.axis[2].hold_torque);
}

static void start_reprog_from_config(uint32_t now)
{
    const dm4310_reprog_req_t req = {
        .old_esc_id    = CUSTOM_DM_REPROG_OLD_ESC_ID,
        .new_esc_id    = CUSTOM_DM_REPROG_NEW_ESC_ID,
        .new_master_id = CUSTOM_DM_REPROG_NEW_MASTER_ID,
        .new_ctrl_mode = CUSTOM_DM_REPROG_NEW_CTRL_MODE,
        .write_limits  = (CUSTOM_DM_REPROG_WRITE_LIMITS != 0),
        .p_max         = CUSTOM_DM_REPROG_PMAX,
        .v_max         = CUSTOM_DM_REPROG_VMAX,
        .t_max         = CUSTOM_DM_REPROG_TMAX
    };
    DM4310_ToolStartReprog(CUSTOM_DM_TOOL_CAN_BUS, &req, now);
}

static void read_keys(uint32_t now)
{
    for (unsigned n = 0u; n < 16u; ++n) {
        const int key = SEGGER_RTT_GetKey();
        if (key < 0) {
            break;
        }

        if (DM4310_ToolIsActive()) {
            if (key == 'q' || key == 'Q') {
                if (CUSTOM_TOOL_COMPILE_LOCKED) {
                    SEGGER_RTT_WriteString(0,
                        "INFO: Compile-time tool mode active. Set macro=0 in custom_ctrl_config.h & rebuild.\r\n");
                } else {
                    DM4310_ToolStop();
                    SEGGER_RTT_WriteString(0, "INFO: Exited DM service tool -> resumed controller\r\n");
                }
            }
            continue;
        }

        switch (key) {
        case 'd':
            boot_pending = 0;
            custom_ctrl_cfg.enabled = !custom_ctrl_cfg.enabled;
            if (!custom_ctrl_cfg.enabled) {
                reset_all_gm_controllers();
            }
            SEGGER_RTT_printf(0, "INFO: enabled=%d\r\n", (int)custom_ctrl_cfg.enabled);
            break;

        case 'x':
        case ' ':
            emergency_stop();
            break;

        case 'z':
            CustomCtrl_ZeroAllAxes();
            break;

        case 'g':
            CustomCtrl_CalibrateDmGravity();
            break;

        case '[':
        case ']': {
            const int32_t sel = custom_ctrl_cfg.selected_axis;
            const unsigned dm_idx = (sel == 4) ? CUSTOM_DM_PITCH2 : CUSTOM_DM_PITCH1;
            const float step = (key == ']') ? 0.05f : -0.05f;
            const float lim = custom_ctrl_cfg.dm[dm_idx].max_torque;
            custom_ctrl_cfg.dm[dm_idx].grav_cos_gain =
                clampf(custom_ctrl_cfg.dm[dm_idx].grav_cos_gain + step, lim);
            SEGGER_RTT_printf(0, "INFO: %s grav_cos_gain_x100=%d\r\n",
                              CustomCtrl_DmAxisName((custom_dm_axis_t)dm_idx),
                              (int)lroundf(custom_ctrl_cfg.dm[dm_idx].grav_cos_gain * 100.0f));
            break;
        }

        case 'c':
            CustomCtrl_ClearDmFaults();
            break;

        case 's':
            if (custom_ctrl_cfg.enabled) {
                SEGGER_RTT_WriteString(0, "WARN: Press 'd' or 'x' to disable motors before DM scan\r\n");
            } else {
                DM4310_ToolStartScan(CUSTOM_DM_TOOL_CAN_BUS, now);
            }
            break;

        case 'p':
            if (custom_ctrl_cfg.enabled) {
                SEGGER_RTT_WriteString(0, "WARN: Press 'd' or 'x' to disable motors before DM reprog\r\n");
            } else {
                start_reprog_from_config(now);
            }
            break;

        case '0':
            custom_ctrl_cfg.selected_axis = -1;
            SEGGER_RTT_WriteString(0, "INFO: select = ALL GM3510\r\n");
            break;

        case '1':
        case '2':
        case '3':
            custom_ctrl_cfg.selected_axis = (int32_t)(key - '1');
            SEGGER_RTT_printf(0, "INFO: select = %s (ESC ID %u)\r\n",
                              CustomCtrl_AxisName((custom_ctrl_axis_t)custom_ctrl_cfg.selected_axis),
                              (unsigned)custom_ctrl_cfg.axis[custom_ctrl_cfg.selected_axis].esc_id);
            break;

        case '4':
        case '5':
            custom_ctrl_cfg.selected_axis = (int32_t)(3 + (key - '4'));
            SEGGER_RTT_printf(0, "INFO: select = %s (ESC 0x%03x)\r\n",
                              CustomCtrl_DmAxisName((custom_dm_axis_t)(key - '4')),
                              (unsigned)custom_ctrl_cfg.dm[key - '4'].esc_id);
            break;

        case '+':
        case '=':
            adjust_selected_gain(+1);
            break;

        case '-':
            adjust_selected_gain(-1);
            break;

        case 'h':
            print_help();
            break;

        default:
            break;
        }
    }
}

/* ==================== GM3510 随动阻力保持控制 ==================== */

static void update_gm_speed(gm_runtime_t *rt, const gm3510_measure_t *fb, int online)
{
    if (!online) {
        reset_gm_speed(rt);
        return;
    }

    rt->trq_filt += 0.25f * ((float)fb->torque_raw - rt->trq_filt);

    if (!rt->spd_valid || fb->position_epoch != rt->spd_epoch) {
        rt->spd_valid = 1;
        rt->spd_epoch = fb->position_epoch;
        rt->spd_enc = fb->total_encoder;
        rt->spd_ms = fb->last_rx_ms;
        return;
    }

    const uint32_t dt_ms = fb->last_rx_ms - rt->spd_ms;
    if (dt_ms >= 10u) {
        const int64_t d_enc = fb->total_encoder - rt->spd_enc;
        const float instant_rpm = ((float)d_enc * 60000.0f) /
                                  ((float)GM3510_ENCODER_COUNTS * (float)dt_ms);
        rt->rpm_filt += 0.25f * (instant_rpm - rt->rpm_filt);
        rt->spd_enc = fb->total_encoder;
        rt->spd_ms = fb->last_rx_ms;
    }
}

static float compute_gm_gravity(const custom_axis_setting_t *as, float rel_rad,
                                int grav_enable, float grav_limit)
{
    if (!grav_enable || grav_limit <= 0.0f) {
        return 0.0f;
    }
    const float cos_a = isfinite(as->grav_cos_amp) ? as->grav_cos_amp : 0.0f;
    const float sin_a = isfinite(as->grav_sin_amp) ? as->grav_sin_amp : 0.0f;
    const float raw = (float)as->grav_ff + cos_a * cosf(rel_rad) + sin_a * sinf(rel_rad);
    return isfinite(raw) ? clampf(raw, grav_limit) : 0.0f;
}

static float compute_gm_output(gm_runtime_t *rt, const custom_axis_setting_t *as,
                               const gm3510_measure_t *fb, int enabled, int online,
                               float grav_v, float v_limit, uint32_t now, float dt)
{
    if (!as->active || !enabled || !online || v_limit <= 0.0f) {
        reset_gm_hold(rt);
        return 0.0f;
    }

    const int64_t cur_enc = fb->total_encoder;
    if (!rt->hold_valid || fb->position_epoch != rt->hold_epoch) {
        rt->hold_valid = 1;
        rt->hold_epoch = fb->position_epoch;
        for (unsigned i = 0u; i < CUSTOM_GM3510_VEL_WIN_MS; ++i) {
            rt->enc_ring[i] = cur_enc;
            rt->ms_ring[i] = now;
        }
        rt->ring_idx = 0u;
        rt->out_filt = 0.0f;
        rt->torque_scale = 1.0f;
        rt->hold_state = 0;
        return clampf(grav_v, v_limit);
    }

    const int64_t old_enc = rt->enc_ring[rt->ring_idx];
    const uint32_t old_ms = rt->ms_ring[rt->ring_idx];
    rt->enc_ring[rt->ring_idx] = cur_enc;
    rt->ms_ring[rt->ring_idx] = now;
    rt->ring_idx = (uint8_t)((rt->ring_idx + 1u) % CUSTOM_GM3510_VEL_WIN_MS);

    const uint32_t win_ms = now - old_ms;
    float vel_rpm = 0.0f;
    if (win_ms > 0u) {
        vel_rpm = ((float)(cur_enc - old_enc) * 60000.0f) /
                  ((float)GM3510_ENCODER_COUNTS * (float)win_ms);
    }

    const float max_v = (as->hold_torque > 0) ? clampf((float)as->hold_torque, v_limit) : 0.0f;

    if (as->torque_thresh > 0) {
        const float trq_abs = fabsf(rt->trq_filt);
        const float thresh = (float)as->torque_thresh;
        if (trq_abs > thresh) {
            rt->torque_scale -= 2.0f * ((trq_abs - thresh) / thresh) * dt;
        } else {
            rt->torque_scale += 1.0f * dt;
        }
        rt->torque_scale = clamp_range(rt->torque_scale, 0.0f, 1.0f);
    } else {
        rt->torque_scale = 1.0f;
    }

    const float eff_max_v = max_v * rt->torque_scale;
    const float abs_vel = fabsf(vel_rpm);
    const float v_soft = CUSTOM_GM3510_V_SOFT_RPM;
    const float damp_gain = eff_max_v / CUSTOM_GM3510_DAMP_DENOM_RPM;
    float target_out = 0.0f;

    if (eff_max_v > 0.0f && abs_vel > 0.5f) {
        const float eff_vel = sqrtf(abs_vel * abs_vel + v_soft * v_soft) - v_soft;
        float mag = damp_gain * eff_vel;
        if (mag > eff_max_v) {
            mag = eff_max_v;
        }
        target_out = (vel_rpm > 0.0f ? -1.0f : 1.0f) * mag;
    }

    rt->out_filt += CUSTOM_GM3510_OUT_LPF_ALPHA * (target_out - rt->out_filt);
    if (fabsf(rt->out_filt) < 5.0f && target_out == 0.0f) {
        rt->out_filt = 0.0f;
    }

    rt->hold_state = (rt->out_filt != 0.0f) ? 1 : 0;
    return clampf(grav_v + rt->out_filt, v_limit);
}

static void process_host_cmd(void)
{
    const int32_t cmd = custom_ctrl_host_cmd.cmd;
    if (cmd == CUSTOM_HOST_CMD_NONE) {
        return;
    }
    custom_ctrl_host_cmd.cmd = CUSTOM_HOST_CMD_NONE;

    switch (cmd) {
    case CUSTOM_HOST_CMD_ZERO_ALL:
        CustomCtrl_ZeroAllAxes();
        break;
    case CUSTOM_HOST_CMD_ZERO_GM0:
        CustomCtrl_ZeroAxis(CUSTOM_AXIS_ROLL);
        SEGGER_RTT_WriteString(0, "INFO: Zeroed GM1(ROLL) via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_ZERO_GM1:
        CustomCtrl_ZeroAxis(CUSTOM_AXIS_PITCH);
        SEGGER_RTT_WriteString(0, "INFO: Zeroed GM2(PITCH) via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_ZERO_GM2:
        CustomCtrl_ZeroAxis(CUSTOM_AXIS_YAW);
        SEGGER_RTT_WriteString(0, "INFO: Zeroed GM3(YAW) via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_ZERO_DM0:
        CustomCtrl_ZeroDmPitch(CUSTOM_DM_PITCH1);
        SEGGER_RTT_WriteString(0, "INFO: Zeroed DM_P1 via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_ZERO_DM1:
        CustomCtrl_ZeroDmPitch(CUSTOM_DM_PITCH2);
        SEGGER_RTT_WriteString(0, "INFO: Zeroed DM_P2 via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_CALIB_DM_GRAV:
        CustomCtrl_CalibrateDmGravity();
        break;
    case CUSTOM_HOST_CMD_CLEAR_DM_FAULT:
        CustomCtrl_ClearDmFaults();
        break;
    case CUSTOM_HOST_CMD_ESTOP:
        emergency_stop();
        break;
    case CUSTOM_HOST_CMD_ENABLE:
        boot_pending = 0;
        custom_ctrl_cfg.enabled = 1;
        SEGGER_RTT_WriteString(0, "INFO: Enabled all axes via host cmd\r\n");
        break;
    case CUSTOM_HOST_CMD_CLEAR_GRAV_ALL:
        for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
            custom_ctrl_cfg.axis[i].grav_ff = 0;
            custom_ctrl_cfg.axis[i].grav_cos_amp = 0.0f;
            custom_ctrl_cfg.axis[i].grav_sin_amp = 0.0f;
        }
        for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
            custom_ctrl_cfg.dm[i].grav_ff = 0.0f;
            custom_ctrl_cfg.dm[i].grav_cos_gain = 0.0f;
            custom_ctrl_cfg.dm[i].grav_coupled_gain = 0.0f;
        }
        SEGGER_RTT_WriteString(0, "INFO: Cleared all gravity compensation params via host cmd\r\n");
        break;
    default:
        break;
    }
    custom_ctrl_host_cmd.ack++;
}

/* ==================== DM4310 双 Pitch 控制器状态机 ==================== */

static void enter_dm_enabled_hold(dm_runtime_t *rt, float cur_pos)
{
    rt->holding = 1;
    rt->anchor_pos = cur_pos;
    rt->hold_blend = 0.0f; /* 平滑斜坡渐入驻停，无启动冲击 */
    rt->stop_timer_ms = 0u;
}

static void update_dm_axis(unsigned idx, const custom_ctrl_setting_t *all_cfg, int global_en, uint32_t now)
{
    const custom_dm_setting_t *ds = &all_cfg->dm[idx];
    dm_runtime_t *rt = &dm_rt[idx];

    /* 原子快照读取 ISR 数据 */
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool has_rx = rt->has_rx;
    const uint32_t last_rx_ms = rt->last_rx_ms;
    const uint32_t rx_cnt = rt->rx_count;
    const dm4310_feedback_t fb = rt->fb;
    const bool reg_ok = rt->reg_reply_ok;
    const uint32_t reg_val = rt->reg_reply_val;
    if (reg_ok) {
        rt->reg_reply_ok = false;
    }
    __set_PRIMASK(irq);

    const bool online = ds->active && has_rx &&
                        ((uint32_t)(now - last_rx_ms) < CUSTOM_DM_FEEDBACK_TIMEOUT_MS);
    const bool want_run = ds->active && (global_en != 0) &&
                          (ds->policy != CUSTOM_DM_POLICY_READ_ONLY);

    if (!ds->active) {
        rt->state = DM_RT_OFFLINE;
        rt->last_torque_cmd = 0.0f;
        rt->last_eff_kp = 0.0f;
        rt->last_eff_kd = 0.0f;
        rt->holding = 0;
    } else if ((uint32_t)(now - boot_ms) >= CUSTOM_DM_STARTUP_DELAY_MS) {
        switch (rt->state) {
        case DM_RT_OFFLINE:
            if (online) {
                if (CUSTOM_DM4310_AUTO_READ_LIMITS && !rt->limits_synced) {
                    rt->state = DM_RT_CONFIG;
                    rt->cfg_step = 0u;
                    rt->cfg_retries = 0u;
                    rt->state_ms = now - 60u;
                } else {
                    rt->state = (fb.status >= 8u) ? DM_RT_FAULT : DM_RT_READY;
                    rt->state_ms = now;
                }
            } else if ((uint32_t)(now - rt->poll_ms) >= CUSTOM_DM_POLL_PERIOD_MS) {
                /* 失能态统一用 0xFD 轮询刷新反馈，同时兼容新版与不支持 0x7FF(0xCC) 的老版固件 */
                if (DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id)) {
                    rt->poll_ms = now;
                }
            }
            break;

        case DM_RT_CONFIG:
            if (reg_ok) {
                float f = 0.0f;
                memcpy(&f, &reg_val, sizeof(f));
                if (isfinite(f) && f > 0.0f) {
                    if (rt->cfg_step == 0u) rt->lim.p_max = f;
                    else if (rt->cfg_step == 1u) rt->lim.v_max = f;
                    else if (rt->cfg_step == 2u) rt->lim.t_max = f;
                }
                rt->cfg_step++;
                rt->cfg_retries = 0u;
                rt->state_ms = now - 60u;
                if (rt->cfg_step >= 3u) {
                    rt->limits_synced = true;
                    rt->state = DM_RT_READY;
                    rt->state_ms = now;
                }
            } else if ((uint32_t)(now - rt->state_ms) >= 50u) {
                if (rt->cfg_retries >= 2u) {
                    /* 老版固件不支持 0x33 读寄存器：直接沿用配置表默认量程并进入 READY，不阻塞上线 */
                    rt->awaiting_reg = 0u;
                    rt->limits_synced = true;
                    rt->state = DM_RT_READY;
                    rt->state_ms = now;
                } else {
                    const uint8_t reg = k_dm_limit_regs[rt->cfg_step];
                    rt->awaiting_reg = reg;
                    if (DM4310_ServiceReadReg(CUSTOM_DM_CAN_BUS, ds->esc_id, reg)) {
                        rt->state_ms = now;
                        rt->cfg_retries++;
                    }
                }
            }
            break;

        case DM_RT_READY:
            rt->last_torque_cmd = 0.0f;
            rt->last_eff_kp = 0.0f;
            rt->last_eff_kd = 0.0f;
            rt->holding = 0;
            if (!online) {
                rt->state = DM_RT_OFFLINE;
                break;
            }
            if (fb.status >= 8u) {
                (void)DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id);
                rt->state = DM_RT_FAULT;
                break;
            }
            if (want_run) {
                enter_dm_enabled_hold(rt, fb.pos);
                const float sign = (ds->angle_sign < 0) ? -1.0f : 1.0f;
                custom_ctrl_cfg.dm[idx].hold_target_rad = sign * (fb.pos - rt->zero_rad);
                if (fb.status == 1u) {
                    rt->state = DM_RT_ENABLED;
                    rt->ctrl_ms = now - CUSTOM_DM_CTRL_PERIOD_MS;
                } else {
                    rt->state = DM_RT_ENABLING;
                    rt->state_ms = now;
                    rt->poll_ms = now - 50u;
                }
                break;
            }
            if ((uint32_t)(now - rt->poll_ms) >= CUSTOM_DM_POLL_PERIOD_MS) {
                if (DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id)) {
                    rt->poll_ms = now;
                }
            }
            break;

        case DM_RT_ENABLING:
            if (!want_run) {
                rt->state = DM_RT_DISABLING;
                rt->disable_cnt = 0u;
                rt->state_ms = now - 10u;
                break;
            }
            if (online && fb.status == 1u) {
                enter_dm_enabled_hold(rt, fb.pos);
                rt->state = DM_RT_ENABLED;
                rt->ctrl_ms = now - CUSTOM_DM_CTRL_PERIOD_MS;
                break;
            }
            if (online && fb.status >= 8u) {
                (void)DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id);
                rt->state = DM_RT_FAULT;
                break;
            }
            if ((uint32_t)(now - rt->state_ms) >= CUSTOM_DM_ENABLE_TIMEOUT_MS) {
                (void)DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id);
                rt->state = DM_RT_FAULT;
                break;
            }
            if ((uint32_t)(now - rt->poll_ms) >= 40u) {
                if (DM4310_SendEnable(CUSTOM_DM_CAN_BUS, ds->esc_id)) {
                    rt->poll_ms = now;
                }
            }
            break;

        case DM_RT_ENABLED:
            if (!want_run) {
                rt->state = DM_RT_DISABLING;
                rt->disable_cnt = 0u;
                rt->state_ms = now - 10u;
                break;
            }
            if (!online || fb.status >= 8u || fb.status != 1u) {
                (void)DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id);
                rt->state = DM_RT_FAULT;
                rt->last_torque_cmd = 0.0f;
                rt->last_eff_kp = 0.0f;
                rt->last_eff_kd = 0.0f;
                rt->holding = 0;
                break;
            }
            if ((uint32_t)(now - rt->ctrl_ms) >= CUSTOM_DM_CTRL_PERIOD_MS) {
                const uint32_t ctrl_dt_ms = (uint32_t)(now - rt->ctrl_ms);
                const float ctrl_dt_s = (ctrl_dt_ms > 20u ? 20u : ctrl_dt_ms) * 0.001f;
                const float sign = (ds->angle_sign < 0) ? -1.0f : 1.0f;
                const float rel_rad = sign * (fb.pos - rt->zero_rad);

                /* 1) 双连杆重力补偿前馈（支持串联耦合 θ1 + θ2 或各自独立） */
                const float th1 = (idx == CUSTOM_DM_PITCH1)
                                  ? rel_rad
                                  : custom_ctrl_mon.dm[CUSTOM_DM_PITCH1].rel_rad;
                const float th2 = (idx == CUSTOM_DM_PITCH2)
                                  ? rel_rad
                                  : custom_ctrl_mon.dm[CUSTOM_DM_PITCH2].rel_rad;
                const float th2_world = CUSTOM_DM_GRAV_COUPLED ? (th1 + th2) : th2;

                float tau_g_user = 0.0f;
                if (all_cfg->grav_enable) {
                    tau_g_user = ds->grav_ff;
                    if (idx == CUSTOM_DM_PITCH1) {
                        tau_g_user += ds->grav_cos_gain * cosf(th1 + ds->grav_cos_phase) +
                                      ds->grav_coupled_gain * cosf(th2_world + all_cfg->dm[CUSTOM_DM_PITCH2].grav_cos_phase);
                    } else {
                        tau_g_user += ds->grav_cos_gain * cosf(th2_world + ds->grav_cos_phase);
                    }
                }
                float tau_cmd = sign * tau_g_user;

                /* 2) 可选软限位虚拟墙（仅越界时平滑推回） */
                if (ds->soft_limit_enable) {
                    const float wall_kp = (ds->soft_limit_kp > 0.0f) ? ds->soft_limit_kp : 0.0f;
                    if (rel_rad < ds->pos_min_rad) {
                        tau_cmd += sign * wall_kp * (ds->pos_min_rad - rel_rad);
                    } else if (rel_rad > ds->pos_max_rad) {
                        tau_cmd += sign * wall_kp * (ds->pos_max_rad - rel_rad);
                    }
                }

                const float t_lim = clamp_range(ds->max_torque, 0.0f, rt->lim.t_max);
                tau_cmd = clampf(tau_cmd, t_lim);

                /* 3) 模式输出合成 */
                float cmd_pos = 0.0f;
                float cmd_kp = 0.0f;
                float cmd_kd = clamp_range(ds->kd, 0.0f, rt->lim.kd_max);

                if (ds->policy == CUSTOM_DM_POLICY_GRAV_HOLD) {
                    const float vel_abs = fabsf(fb.vel);
                    const float break_rad = (ds->hold_break_rad > 0.01f) ? ds->hold_break_rad : 0.01f;
                    const float move_vth  = (ds->move_vel_thresh > 0.05f) ? ds->move_vel_thresh : 0.05f;
                    const float stop_vth  = (ds->stop_vel_thresh > 0.01f) ? ds->stop_vel_thresh : 0.01f;

                    if (rt->holding) {
                        const float ramp_s = (CUSTOM_DM_HOLD_RAMP_MS > 0u)
                                             ? ((float)CUSTOM_DM_HOLD_RAMP_MS * 0.001f) : 0.001f;
                        rt->hold_blend += ctrl_dt_s / ramp_s;
                        if (rt->hold_blend > 1.0f) rt->hold_blend = 1.0f;

                        /* 施加外力（位移越过轻推门槛或速度越过门槛）-> 立刻释放为轻阻尼随动，零回弹 */
                        const float err_abs = fabsf(fb.pos - rt->anchor_pos);
                        if ((rt->hold_blend >= 0.25f && err_abs > break_rad) || (vel_abs > move_vth)) {
                            rt->holding = 0;
                            rt->stop_timer_ms = 0u;
                        }
                    } else {
                        const float rel_s = (CUSTOM_DM_RELEASE_RAMP_MS > 0u)
                                            ? ((float)CUSTOM_DM_RELEASE_RAMP_MS * 0.001f) : 0.001f;
                        rt->hold_blend -= ctrl_dt_s / rel_s;
                        if (rt->hold_blend < 0.0f) rt->hold_blend = 0.0f;

                        /* 拖动时锚点实时跟随当前位置，保证绝不回弹 */
                        rt->anchor_pos = fb.pos;

                        /* 外力消失、静止超过 stop_dwell_ms -> 自动锁定当前位置驻停 */
                        if (vel_abs < stop_vth) {
                            rt->stop_timer_ms += ctrl_dt_ms;
                            if (rt->stop_timer_ms >= ds->stop_dwell_ms) {
                                rt->anchor_pos = fb.pos;
                                rt->holding = 1;
                                rt->stop_timer_ms = 0u;
                            }
                        } else {
                            rt->stop_timer_ms = 0u;
                        }
                    }

                    const float hold_kp = clamp_range(ds->hold_kp, 0.0f, rt->lim.kp_max);
                    const float hold_kd = clamp_range(ds->hold_kd, 0.0f, rt->lim.kd_max);
                    cmd_pos = clampf(rt->anchor_pos, rt->lim.p_max);
                    cmd_kp  = hold_kp * rt->hold_blend;
                    cmd_kd  = cmd_kd + (hold_kd - cmd_kd) * rt->hold_blend;
                } else if (ds->policy == CUSTOM_DM_POLICY_MIT_HOLD) {
                    rt->holding = 1;
                    cmd_kp = clamp_range(ds->kp, 0.0f, rt->lim.kp_max);
                    cmd_pos = clampf(rt->zero_rad + sign * ds->hold_target_rad, rt->lim.p_max);
                } else {
                    rt->holding = 0;
                }

                if (DM4310_SendMIT(CUSTOM_DM_CAN_BUS, ds->esc_id, &rt->lim,
                                   cmd_pos, 0.0f, cmd_kp, cmd_kd, tau_cmd)) {
                    rt->ctrl_ms = now;
                    rt->tx_count++;
                    rt->last_torque_cmd = tau_cmd;
                    rt->last_eff_kp = cmd_kp;
                    rt->last_eff_kd = cmd_kd;
                } else {
                    custom_ctrl_mon.tx_dm_fail++;
                }
            }
            break;

        case DM_RT_DISABLING:
            rt->last_torque_cmd = 0.0f;
            rt->last_eff_kp = 0.0f;
            rt->last_eff_kd = 0.0f;
            rt->holding = 0;
            if ((uint32_t)(now - rt->state_ms) >= 10u) {
                if (DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id)) {
                    rt->state_ms = now;
                    if (++rt->disable_cnt >= 3u) {
                        rt->state = online ? DM_RT_READY : DM_RT_OFFLINE;
                    }
                }
            }
            break;

        case DM_RT_FAULT:
        default:
            rt->last_torque_cmd = 0.0f;
            rt->last_eff_kp = 0.0f;
            rt->last_eff_kd = 0.0f;
            rt->holding = 0;
            if ((uint32_t)(now - rt->poll_ms) >= 100u) {
                if (DM4310_SendDisable(CUSTOM_DM_CAN_BUS, ds->esc_id)) {
                    rt->poll_ms = now;
                }
            }
            break;
        }
    }

    /* 更新 Live Watch 观测区 */
    const float sign = (ds->angle_sign < 0) ? -1.0f : 1.0f;
    const float rel_rad = has_rx ? (sign * (fb.pos - rt->zero_rad)) : 0.0f;

    custom_ctrl_mon.dm[idx].online        = online ? 1 : 0;
    custom_ctrl_mon.dm[idx].state         = rt->state;
    custom_ctrl_mon.dm[idx].status_code   = fb.status;
    custom_ctrl_mon.dm[idx].holding       = rt->holding;
    custom_ctrl_mon.dm[idx].abs_rad       = fb.pos;
    custom_ctrl_mon.dm[idx].abs_deg       = fb.pos * CUSTOM_RAD_TO_DEG;
    custom_ctrl_mon.dm[idx].rel_rad       = rel_rad;
    custom_ctrl_mon.dm[idx].rel_deg       = rel_rad * CUSTOM_RAD_TO_DEG;
    custom_ctrl_mon.dm[idx].vel_rad_s     = fb.vel;
    custom_ctrl_mon.dm[idx].torque_nm     = fb.torque;
    custom_ctrl_mon.dm[idx].torque_cmd_nm = rt->last_torque_cmd;
    custom_ctrl_mon.dm[idx].eff_kp        = rt->last_eff_kp;
    custom_ctrl_mon.dm[idx].eff_kd        = rt->last_eff_kd;
    custom_ctrl_mon.dm[idx].temp_mos      = fb.temp_mos;
    custom_ctrl_mon.dm[idx].temp_rotor    = fb.temp_rotor;
    custom_ctrl_mon.dm[idx].p_max         = rt->lim.p_max;
    custom_ctrl_mon.dm[idx].v_max         = rt->lim.v_max;
    custom_ctrl_mon.dm[idx].t_max         = rt->lim.t_max;
    custom_ctrl_mon.dm[idx].rx_count      = rx_cnt;
    custom_ctrl_mon.dm[idx].tx_count      = rt->tx_count;
}

/* ==================== 裁判系统 0x0302 五轴角度帧回传 ==================== */

#if CUSTOM_CTRL_REFEREE_TX_ENABLE
static void send_referee_custom_frame(const custom_ctrl_angles_t *ang)
{
    if (huart1.gState != HAL_UART_STATE_READY) {
        custom_ctrl_mon.tx_referee_skip++;
        return;
    }

    /* 帧头 5 字节：SOF(1) + data_length(2) + seq(1) + CRC8(1) */
    referee_tx_buf[0] = REFEREE_SOF;
    referee_tx_buf[1] = (uint8_t)(REFEREE_PAYLOAD_LEN & 0xFFu);
    referee_tx_buf[2] = (uint8_t)((REFEREE_PAYLOAD_LEN >> 8) & 0xFFu);
    referee_tx_buf[3] = referee_seq++;
    referee_tx_buf[4] = dji_crc8(referee_tx_buf, 4u);

    /* 命令码 2 字节：0x0302 小端 */
    referee_tx_buf[5] = (uint8_t)(REFEREE_CMD_CUSTOM & 0xFFu);
    referee_tx_buf[6] = (uint8_t)((REFEREE_CMD_CUSTOM >> 8) & 0xFFu);

    /* 30 字节负载：5 轴相对角度 (5*float=20B) + 3 路 GM3510 原始编码器 (6B) + mask/flags/rsv (4B) */
    uint8_t *p = &referee_tx_buf[7];
    const uint16_t reserved = 0u;
    memcpy(p + 0,  &ang->dm_pitch_deg[0], 4u);
    memcpy(p + 4,  &ang->dm_pitch_deg[1], 4u);
    memcpy(p + 8,  &ang->gm3510_deg[0],   4u);
    memcpy(p + 12, &ang->gm3510_deg[1],   4u);
    memcpy(p + 16, &ang->gm3510_deg[2],   4u);
    memcpy(p + 20, &ang->raw_angle[0],    2u);
    memcpy(p + 22, &ang->raw_angle[1],    2u);
    memcpy(p + 24, &ang->raw_angle[2],    2u);
    p[26] = ang->online_mask;
    p[27] = ang->status_flags;
    memcpy(p + 28, &reserved,             2u);

    const uint16_t crc16 = dji_crc16(referee_tx_buf, 7u + REFEREE_PAYLOAD_LEN);
    referee_tx_buf[7u + REFEREE_PAYLOAD_LEN]      = (uint8_t)(crc16 & 0xFFu);
    referee_tx_buf[7u + REFEREE_PAYLOAD_LEN + 1u] = (uint8_t)((crc16 >> 8) & 0xFFu);

    if (HAL_UART_Transmit_DMA(&huart1, referee_tx_buf, REFEREE_FRAME_LEN) == HAL_OK) {
        custom_ctrl_mon.tx_referee_cnt++;
    } else {
        custom_ctrl_mon.tx_referee_skip++;
    }
}
#endif

/* ==================== 初始化与 1 kHz 主更新 ==================== */

void CustomCtrl_Init(void)
{
    boot_ms = last_update_ms = last_log_ms = last_referee_tx_ms = HAL_GetTick();
    memset(gm_rt, 0, sizeof(gm_rt));
    memset(dm_rt, 0, sizeof(dm_rt));
    memset(&latest_angles, 0, sizeof(latest_angles));
    reset_all_gm_controllers();

    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        dm_rt[i].lim.p_max  = CUSTOM_DM4310_P_MAX;
        dm_rt[i].lim.v_max  = CUSTOM_DM4310_V_MAX;
        dm_rt[i].lim.t_max  = CUSTOM_DM4310_T_MAX;
        dm_rt[i].lim.kp_max = CUSTOM_DM4310_KP_MAX;
        dm_rt[i].lim.kd_max = CUSTOM_DM4310_KD_MAX;
        dm_rt[i].zero_rad   = k_dm_zero_defaults[i];
        dm_rt[i].state      = DM_RT_OFFLINE;
    }

    BSP_CAN_RegisterDmRxCallback(dm_can_rx_callback);

    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    const uint32_t ts1 = ((hcan1.Init.TimeSeg1 >> 16) + 1u);
    const uint32_t ts2 = ((hcan1.Init.TimeSeg2 >> 20) + 1u);
    const uint32_t bitrate = pclk1 / (hcan1.Init.Prescaler * (1u + ts1 + ts2));
    SEGGER_RTT_printf(0, "\r\nC-Board CAN1(PD0/PD1) & CAN2(PB5/PB6) PCLK1=%u bitrate=%u\r\n",
                      (unsigned)pclk1, (unsigned)bitrate);

#if CUSTOM_DM_SCAN_ENABLE
    DM4310_ToolStartScan(CUSTOM_DM_TOOL_CAN_BUS, boot_ms);
    return;
#elif CUSTOM_DM_REPROG_ENABLE
    start_reprog_from_config(boot_ms);
    return;
#elif CUSTOM_DM_ZERO_ENABLE
    DM4310_ToolStartZero(CUSTOM_DM_TOOL_CAN_BUS, CUSTOM_DM_ZERO_TARGET_ESC_ID, boot_ms);
    return;
#else
    print_help();
#endif
}

void CustomCtrl_Update(uint32_t now)
{
    const uint32_t elapsed = now - last_update_ms;
    if (elapsed == 0u) {
        return;
    }
    last_update_ms = now;
    const float dt = (elapsed > 10u ? 10u : elapsed) * 0.001f;

    read_keys(now);
    process_host_cmd();

    /* 若处于达妙服务帧工具模式（扫描 / 改 ID / 标零），屏蔽一切电机使能与输出 */
    if (DM4310_ToolIsActive()) {
        DM4310_ToolUpdate(now);
        return;
    }

    custom_ctrl_setting_t cfg = custom_ctrl_cfg;

    /* 1. 原子快照读取 3 颗 GM3510 反馈 */
    gm3510_measure_t gm_fb[CUSTOM_AXIS_COUNT];
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        gm_fb[i] = gm3510_motors[gm_slot_from_axis(i)];
    }
    __set_PRIMASK(primask);
    now = HAL_GetTick();

    uint8_t online_mask = 0u;
    int gm_online[CUSTOM_AXIS_COUNT];
    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        gm_online[i] = cfg.axis[i].active &&
                       (gm_fb[i].msg_cnt != 0u) &&
                       ((uint32_t)(now - gm_fb[i].last_rx_ms) < CUSTOM_GM3510_OFFLINE_TIMEOUT_MS);
        if (gm_online[i]) {
            online_mask |= (uint8_t)(1u << i);
        }
    }

    /* 2. 先更新 2 颗 DM4310 状态（使用当前 enabled，若首次上线则下面自动使能） */
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        update_dm_axis(i, &cfg, cfg.enabled, now);
        if (custom_ctrl_mon.dm[i].online) {
            online_mask |= (uint8_t)(1u << (CUSTOM_AXIS_COUNT + i));
        }
    }

    if (boot_pending && online_mask != 0u) {
        custom_ctrl_cfg.enabled = 1;
        cfg.enabled = 1;
        boot_pending = 0;
    }
    if (online_mask == 0u) {
        custom_ctrl_cfg.enabled = 0;
        cfg.enabled = 0;
    }

    /* 3. 计算 3 颗 GM3510 输出并按物理 ESC ID 填入 0x1FF 槽位 */
    const float v_limit = (cfg.voltage_limit > 0)
                          ? clampf((float)cfg.voltage_limit, (float)GM3510_VOLTAGE_MAX)
                          : 0.0f;
    const float g_limit = (cfg.grav_limit > 0)
                          ? clampf((float)cfg.grav_limit, v_limit)
                          : 0.0f;
    int16_t voltages[GM3510_MAX_MOTOR_COUNT] = {0, 0, 0};

    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        gm_runtime_t *rt = &gm_rt[i];
        const custom_axis_setting_t *as = &cfg.axis[i];

        update_gm_speed(rt, &gm_fb[i], gm_online[i]);

        if (gm_online[i] && (!rt->zero_valid || gm_fb[i].position_epoch != rt->zero_epoch)) {
            rt->zero_valid = 1;
            rt->zero_epoch = gm_fb[i].position_epoch;
            rt->zero_encoder = gm_fb[i].total_encoder;
        }

        const float sign = (as->angle_sign < 0) ? -1.0f : 1.0f;
        const int64_t rel_enc = rt->zero_valid ? (gm_fb[i].total_encoder - rt->zero_encoder) : 0;
        const float abs_deg = (float)gm_fb[i].angle * CUSTOM_ENC_TO_DEG;
        const float rel_deg = sign * (float)rel_enc * CUSTOM_ENC_TO_DEG;
        const float rel_rad = sign * (float)rel_enc * CUSTOM_ENC_TO_RAD;

        const float grav_v = (as->active && cfg.enabled && gm_online[i])
                             ? compute_gm_gravity(as, rel_rad, cfg.grav_enable, g_limit)
                             : 0.0f;
        const float out_v = compute_gm_output(
            rt, as, &gm_fb[i], cfg.enabled, gm_online[i], grav_v, v_limit, now, dt);
        const uint8_t slot = gm_slot_from_axis(i);
        voltages[slot] = (int16_t)out_v;

        custom_ctrl_mon.axis[i].online        = gm_online[i];
        custom_ctrl_mon.axis[i].raw_angle     = gm_fb[i].angle;
        custom_ctrl_mon.axis[i].abs_deg       = abs_deg;
        custom_ctrl_mon.axis[i].rel_deg       = rel_deg;
        custom_ctrl_mon.axis[i].rel_rad       = rel_rad;
        custom_ctrl_mon.axis[i].est_rpm       = (int32_t)rt->rpm_filt;
        custom_ctrl_mon.axis[i].torque_raw    = gm_fb[i].torque_raw;
        custom_ctrl_mon.axis[i].torque_filt   = (int32_t)rt->trq_filt;
        custom_ctrl_mon.axis[i].hold_state    = rt->hold_state;
        custom_ctrl_mon.axis[i].grav_cmd      = (int32_t)grav_v;
        custom_ctrl_mon.axis[i].voltage_cmd   = (int32_t)voltages[slot];
        custom_ctrl_mon.axis[i].total_encoder = gm_fb[i].total_encoder;
        custom_ctrl_mon.axis[i].zero_encoder  = rt->zero_encoder;
    }

    if (GM3510_SendVoltages(CAN_GetHandle(CUSTOM_GM3510_CAN_BUS), voltages) != HAL_OK) {
        custom_ctrl_mon.tx_can_fail++;
    }

    uint8_t status_flags = 0u;
    if (cfg.enabled) status_flags |= 0x01u;
    if (custom_ctrl_mon.dm[CUSTOM_DM_PITCH1].state == DM_RT_ENABLED) status_flags |= 0x02u;
    if (custom_ctrl_mon.dm[CUSTOM_DM_PITCH2].state == DM_RT_ENABLED) status_flags |= 0x04u;
    if (custom_ctrl_mon.dm[CUSTOM_DM_PITCH1].state == DM_RT_FAULT ||
        custom_ctrl_mon.dm[CUSTOM_DM_PITCH2].state == DM_RT_FAULT) {
        status_flags |= 0x08u;
    }

    custom_ctrl_mon.online_mask = online_mask;

    /* 4. 原子更新 5 轴角度快照 */
    custom_ctrl_angles_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.roll_deg      = custom_ctrl_mon.axis[CUSTOM_AXIS_ROLL].rel_deg;
    snap.pitch_deg     = custom_ctrl_mon.axis[CUSTOM_AXIS_PITCH].rel_deg;
    snap.yaw_deg       = custom_ctrl_mon.axis[CUSTOM_AXIS_YAW].rel_deg;
    snap.roll_rad      = custom_ctrl_mon.axis[CUSTOM_AXIS_ROLL].rel_rad;
    snap.pitch_rad     = custom_ctrl_mon.axis[CUSTOM_AXIS_PITCH].rel_rad;
    snap.yaw_rad       = custom_ctrl_mon.axis[CUSTOM_AXIS_YAW].rel_rad;
    snap.roll_abs_deg  = custom_ctrl_mon.axis[CUSTOM_AXIS_ROLL].abs_deg;
    snap.pitch_abs_deg = custom_ctrl_mon.axis[CUSTOM_AXIS_PITCH].abs_deg;
    snap.yaw_abs_deg   = custom_ctrl_mon.axis[CUSTOM_AXIS_YAW].abs_deg;

    for (unsigned i = 0u; i < CUSTOM_AXIS_COUNT; ++i) {
        snap.gm3510_deg[i]     = custom_ctrl_mon.axis[i].rel_deg;
        snap.gm3510_rad[i]     = custom_ctrl_mon.axis[i].rel_rad;
        snap.gm3510_abs_deg[i] = custom_ctrl_mon.axis[i].abs_deg;
        snap.raw_angle[i]      = custom_ctrl_mon.axis[i].raw_angle;
    }
    for (unsigned i = 0u; i < CUSTOM_DM_COUNT; ++i) {
        snap.dm_pitch_deg[i]     = custom_ctrl_mon.dm[i].rel_deg;
        snap.dm_pitch_rad[i]     = custom_ctrl_mon.dm[i].rel_rad;
        snap.dm_pitch_abs_deg[i] = custom_ctrl_mon.dm[i].abs_deg;
        snap.dm_pitch_vel[i]     = custom_ctrl_mon.dm[i].vel_rad_s;
        snap.dm_pitch_torque[i]  = custom_ctrl_mon.dm[i].torque_nm;
    }
    snap.online_mask  = online_mask;
    snap.status_flags = status_flags;
    snap.timestamp_ms = now;

    const uint32_t pm2 = __get_PRIMASK();
    __disable_irq();
    latest_angles = snap;
    __set_PRIMASK(pm2);

#if CUSTOM_CTRL_REFEREE_TX_ENABLE
    if ((uint32_t)(now - last_referee_tx_ms) >= CUSTOM_CTRL_REFEREE_TX_PERIOD_MS) {
        last_referee_tx_ms = now;
        send_referee_custom_frame(&snap);
    }
#endif

    /* 5. RTT 周期日志（无 %f，角度 x10 定点打印） */
    if ((uint32_t)(now - last_log_ms) >= CUSTOM_CTRL_LOG_PERIOD_MS) {
        last_log_ms = now;
        const uint32_t first_esr1 = can1_first_error_esr;
        if (first_esr1 != 0u) {
            SEGGER_RTT_printf(0, "CAN1 first_lec=%u t_ms=%u ESR=0x%x TSR=0x%x\r\n",
                              (unsigned)((first_esr1 & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos),
                              (unsigned)can1_first_error_ms,
                              (unsigned)first_esr1,
                              (unsigned)can1_first_error_tsr);
        }

        SEGGER_RTT_printf(0,
            "ctrl en=%d mask=0x%02x | GM1:%d(%d) GM2:%d(%d) GM3:%d(%d) | P1[%s/%s]:%d(t=%d,g=%d) P2[%s/%s]:%d(t=%d,g=%d)\r\n",
            (int)cfg.enabled,
            (unsigned)online_mask,
            (int)(snap.gm3510_deg[0] * 10.0f), (int)custom_ctrl_mon.axis[0].voltage_cmd,
            (int)(snap.gm3510_deg[1] * 10.0f), (int)custom_ctrl_mon.axis[1].voltage_cmd,
            (int)(snap.gm3510_deg[2] * 10.0f), (int)custom_ctrl_mon.axis[2].voltage_cmd,
            dm_state_str(custom_ctrl_mon.dm[0].state),
            custom_ctrl_mon.dm[0].holding ? "HLD" : "MOV",
            (int)(snap.dm_pitch_deg[0] * 10.0f),
            (int)(snap.dm_pitch_torque[0] * 100.0f),
            (int)(custom_ctrl_mon.dm[0].torque_cmd_nm * 100.0f),
            dm_state_str(custom_ctrl_mon.dm[1].state),
            custom_ctrl_mon.dm[1].holding ? "HLD" : "MOV",
            (int)(snap.dm_pitch_deg[1] * 10.0f),
            (int)(snap.dm_pitch_torque[1] * 100.0f),
            (int)(custom_ctrl_mon.dm[1].torque_cmd_nm * 100.0f));

        if (online_mask != 0x1Fu || custom_ctrl_mon.tx_can_fail != 0u || custom_ctrl_mon.tx_dm_fail != 0u) {
            SEGGER_RTT_printf(0,
                "CAN1 rx=%u last=0x%x ESR=0x%x | CAN2 rx=%u last=0x%x ESR=0x%x | gm_fail=%u dm_fail=%u uart=%u\r\n",
                (unsigned)can1_rx_frames, (unsigned)can1_last_rx_id, (unsigned)hcan1.Instance->ESR,
                (unsigned)can2_rx_frames, (unsigned)can2_last_rx_id, (unsigned)hcan2.Instance->ESR,
                (unsigned)custom_ctrl_mon.tx_can_fail, (unsigned)custom_ctrl_mon.tx_dm_fail,
                (unsigned)custom_ctrl_mon.tx_referee_cnt);
        }
    }
}
