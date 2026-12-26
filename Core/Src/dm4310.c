#include "dm4310.h"
#include "bsp_can.h"
#include "custom_ctrl_config.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include <string.h>

/* ==================== 内部编解码辅助 ==================== */

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t to_milli(float val)
{
    if (!isfinite(val)) {
        return 0;
    }
    return (int32_t)lroundf(val * 1000.0f);
}

static void format_float_x100(float val, bool valid, int *whole, int *frac, const char **sign)
{
    if (!valid || !isfinite(val)) {
        *sign = "";
        *whole = 0;
        *frac = 0;
        return;
    }
    long scaled = lroundf(val * 100.0f);
    *sign = (scaled < 0) ? "-" : "";
    long abs_val = (scaled < 0) ? -scaled : scaled;
    *whole = (int)(abs_val / 100);
    *frac = (int)(abs_val % 100);
}

static float clamp_finite(float x, float lo, float hi)
{
    if (!isfinite(x)) {
        x = 0.0f;
    }
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    if (!(x_max > x_min)) {
        return 0u;
    }
    const float clamped = clamp_finite(x, x_min, x_max);
    const float norm = (clamped - x_min) / (x_max - x_min);
    const uint32_t max_val = (1u << bits) - 1u;
    long raw = lroundf(norm * (float)max_val);
    if (raw < 0) raw = 0;
    if ((uint32_t)raw > max_val) raw = (long)max_val;
    return (uint16_t)raw;
}

static float uint_to_float(uint16_t x_int, float x_min, float x_max, uint8_t bits)
{
    const uint32_t max_val = (1u << bits) - 1u;
    return ((float)x_int / (float)max_val) * (x_max - x_min) + x_min;
}

/* ==================== 0x7FF 服务帧直接接口 ==================== */

bool DM4310_ServiceSendRaw(uint8_t bus, uint16_t esc_id, uint8_t op, uint8_t reg,
                           const uint8_t payload[4], uint8_t dlc)
{
    uint8_t data[8] = {
        (uint8_t)(esc_id & 0xFFu),
        (uint8_t)((esc_id >> 8) & 0xFFu),
        op,
        reg,
        0u, 0u, 0u, 0u
    };
    if (payload != NULL) {
        data[4] = payload[0];
        data[5] = payload[1];
        data[6] = payload[2];
        data[7] = payload[3];
    }
    if (dlc != 4u && dlc != 8u) {
        dlc = 8u;
    }
    return CAN_BusSendStd(bus, DM_SERVICE_STD_ID, dlc, data);
}

bool DM4310_ServiceReadReg(uint8_t bus, uint16_t esc_id, uint8_t reg)
{
    return DM4310_ServiceSendRaw(bus, esc_id, DM_OP_READ_REG, reg, NULL, 8u);
}

bool DM4310_ServiceWriteU32(uint8_t bus, uint16_t esc_id, uint8_t reg, uint32_t val)
{
    const uint8_t payload[4] = {
        (uint8_t)(val & 0xFFu),
        (uint8_t)((val >> 8) & 0xFFu),
        (uint8_t)((val >> 16) & 0xFFu),
        (uint8_t)((val >> 24) & 0xFFu)
    };
    return DM4310_ServiceSendRaw(bus, esc_id, DM_OP_WRITE_REG, reg, payload, 8u);
}

bool DM4310_ServiceWriteFloat(uint8_t bus, uint16_t esc_id, uint8_t reg, float val)
{
    uint32_t bits = 0u;
    memcpy(&bits, &val, sizeof(bits));
    return DM4310_ServiceWriteU32(bus, esc_id, reg, bits);
}

bool DM4310_ServiceSaveFlash(uint8_t bus, uint16_t esc_id)
{
    return DM4310_ServiceSendRaw(bus, esc_id, DM_OP_SAVE_FLASH, 0x00u, NULL, 8u);
}

bool DM4310_ServicePollStatus(uint8_t bus, uint16_t esc_id, bool padded_8b)
{
    return DM4310_ServiceSendRaw(bus, esc_id, DM_OP_POLL_STATUS, 0x00u, NULL,
                                 padded_8b ? 8u : 4u);
}

/* ==================== 特殊帧 & MIT 控制编解码 ==================== */

bool DM4310_SendSpecial(uint8_t bus, uint16_t esc_id, uint8_t cmd)
{
    const uint8_t data[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd};
    return CAN_BusSendStd(bus, esc_id, 8u, data);
}

bool DM4310_SendEnable(uint8_t bus, uint16_t esc_id)
{
    return DM4310_SendSpecial(bus, esc_id, DM_CMD_ENABLE);
}

bool DM4310_SendDisable(uint8_t bus, uint16_t esc_id)
{
    return DM4310_SendSpecial(bus, esc_id, DM_CMD_DISABLE);
}

bool DM4310_SendSaveZero(uint8_t bus, uint16_t esc_id)
{
    return DM4310_SendSpecial(bus, esc_id, DM_CMD_SAVE_ZERO);
}

bool DM4310_SendClearErr(uint8_t bus, uint16_t esc_id)
{
    return DM4310_SendSpecial(bus, esc_id, DM_CMD_CLEAR_ERR);
}

void DM4310_PackMIT(uint8_t data[8], const dm4310_limits_t *lim,
                    float pos, float vel, float kp, float kd, float torque)
{
    if (data == NULL || lim == NULL) {
        return;
    }
    const uint16_t p_u  = float_to_uint(pos,    -lim->p_max, lim->p_max, 16u);
    const uint16_t v_u  = float_to_uint(vel,    -lim->v_max, lim->v_max, 12u);
    const uint16_t kp_u = float_to_uint(kp,      0.0f,       lim->kp_max, 12u);
    const uint16_t kd_u = float_to_uint(kd,      0.0f,       lim->kd_max, 12u);
    const uint16_t t_u  = float_to_uint(torque, -lim->t_max, lim->t_max, 12u);

    data[0] = (uint8_t)(p_u >> 8);
    data[1] = (uint8_t)(p_u & 0xFFu);
    data[2] = (uint8_t)(v_u >> 4);
    data[3] = (uint8_t)(((v_u & 0x0Fu) << 4) | ((kp_u >> 8) & 0x0Fu));
    data[4] = (uint8_t)(kp_u & 0xFFu);
    data[5] = (uint8_t)(kd_u >> 4);
    data[6] = (uint8_t)(((kd_u & 0x0Fu) << 4) | ((t_u >> 8) & 0x0Fu));
    data[7] = (uint8_t)(t_u & 0xFFu);
}

bool DM4310_SendMIT(uint8_t bus, uint16_t esc_id, const dm4310_limits_t *lim,
                    float pos, float vel, float kp, float kd, float torque)
{
    uint8_t data[8];
    DM4310_PackMIT(data, lim, pos, vel, kp, kd, torque);
    return CAN_BusSendStd(bus, esc_id, 8u, data);
}

void DM4310_UnpackFeedback(const uint8_t data[8], const dm4310_limits_t *lim,
                           dm4310_feedback_t *fb)
{
    if (data == NULL || lim == NULL || fb == NULL) {
        return;
    }
    const uint16_t p_u = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    const uint16_t v_u = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
    const uint16_t t_u = (uint16_t)(((uint16_t)(data[4] & 0x0Fu) << 8) | data[5]);

    fb->esc_id_low = (uint8_t)(data[0] & 0x0Fu);
    fb->status     = (uint8_t)(data[0] >> 4);
    fb->pos        = uint_to_float(p_u, -lim->p_max, lim->p_max, 16u);
    fb->vel        = uint_to_float(v_u, -lim->v_max, lim->v_max, 12u);
    fb->torque     = uint_to_float(t_u, -lim->t_max, lim->t_max, 12u);
    fb->temp_mos   = (int8_t)data[6];
    fb->temp_rotor = (int8_t)data[7];
}

const char *DM4310_ErrStr(uint8_t status)
{
    switch (status) {
    case 0x0u: return "DISABLED";
    case 0x1u: return "ENABLED";
    case 0x8u: return "OVER_VOLT";
    case 0x9u: return "UNDER_VOLT";
    case 0xAu: return "OVER_CURR";
    case 0xBu: return "MOS_OTEMP";
    case 0xCu: return "COIL_OTEMP";
    case 0xDu: return "COMM_LOST";
    case 0xEu: return "OVERLOAD";
    default:   return "UNKNOWN";
    }
}

const char *DM4310_ModeStr(uint8_t ctrl_mode)
{
    switch (ctrl_mode) {
    case DM_REG_MODE_MIT:       return "MIT";
    case DM_REG_MODE_POS_VEL:   return "POS_VEL";
    case DM_REG_MODE_VEL:       return "VEL";
    case DM_REG_MODE_FORCE_POS: return "FORCE_POS";
    default:                    return "UNKNOWN";
    }
}

/* ==================== 达妙服务帧工具状态机（扫描 / 改 ID / 标零） ==================== */

#define TOOL_PROBES_PER_TICK    2u
#define TOOL_SCAN_SETTLE_MS     60u
#define TOOL_RETRY_DELAY_MS     2000u
#define TOOL_CMD_TIMEOUT_MS     60u
#define TOOL_PROBE_TIMEOUT_MS   50u
#define TOOL_FLASH_WAIT_MS      150u
#define TOOL_LOG_PERIOD_MS      2000u
#define TOOL_ZERO_VERIFY_TOL    0.05f

typedef enum {
    TS_IDLE = 0,
    /* Scan */
    TS_BOOT_WAIT,
    TS_SCAN_LOOP,
    TS_SCAN_SETTLE,
    TS_SCAN_FALLBACK,
    TS_SCAN_FALLBACK_SETTLE,
    TS_RETRY_WAIT,
    TS_SCAN_READ_DETAIL,
    /* Reprog */
    TS_REPROG_PROBE_OLD,
    TS_REPROG_DISABLE,
    TS_REPROG_PRECHECK_MODE,
    TS_REPROG_PRECHECK_MST,
    TS_REPROG_WRITE_MODE,
    TS_REPROG_WRITE_MST,
    TS_REPROG_WRITE_PMAX,
    TS_REPROG_WRITE_VMAX,
    TS_REPROG_WRITE_TMAX,
    TS_REPROG_WRITE_ESC,
    TS_REPROG_PROBE_SETTLE,
    TS_REPROG_PROBE_NEW,
    TS_REPROG_PROBE_OLD_AFTER,
    TS_REPROG_SAVE_FLASH,
    TS_REPROG_SAVE_WAIT,
    TS_REPROG_VERIFY_ESC,
    TS_REPROG_VERIFY_MST,
    TS_REPROG_VERIFY_MODE,
    /* Zero */
    TS_ZERO_PROBE_TARGET,
    TS_ZERO_READ_PMAX,
    TS_ZERO_DISABLE,
    TS_ZERO_POLL_BEFORE,
    TS_ZERO_SEND_FE,
    TS_ZERO_WAIT,
    TS_ZERO_VERIFY_POS,
    /* Terminal */
    TS_DONE,
    TS_ALREADY_OK,
    TS_ERROR
} tool_fsm_state_t;

static const uint8_t k_scan_detail_regs[] = {
    DM_REG_MST_ID, DM_REG_CTRL_MODE, DM_REG_PMAX, DM_REG_VMAX, DM_REG_TMAX
};

static dm4310_tool_kind_t tool_kind = DM_TOOL_NONE;
static tool_fsm_state_t tool_state = TS_IDLE;
static uint8_t tool_bus = CUSTOM_DM_TOOL_CAN_BUS;
static dm4310_reprog_req_t reprog_req;
static uint16_t zero_target_id = DM4310_ID_AUTO;

static dm4310_scan_info_t scan_info;
static dm4310_reprog_info_t reprog_info;
static dm4310_zero_info_t zero_info;

static uint32_t boot_ms = 0u;
static uint32_t step_ms = 0u;
static uint32_t last_log_ms = 0u;
static uint16_t scan_cursor = 0u;
static uint8_t motor_idx = 0u;
static uint8_t reg_idx = 0u;
static uint8_t disable_sent = 0u;
static uint8_t retries = 0u;
static bool cmd_pending = false;
static uint32_t precheck_master_id = 0u;
static uint8_t precheck_mode = 0u;
static const char *err_reason = "";

/* ISR -> 主循环接收邮箱（PRIMASK 临界区保护） */
static volatile uint8_t  rx_found_count = 0u;
static volatile uint16_t rx_found_esc[DM4310_SCAN_MAX_MOTORS];
static volatile uint16_t rx_found_mst[DM4310_SCAN_MAX_MOTORS];
static volatile uint32_t rx_any_count = 0u;
static volatile uint32_t rx_last_id = 0u;
static volatile uint32_t rx_non_gm_count = 0u;
static volatile uint16_t rx_non_gm_id = 0u;
static volatile uint8_t  rx_non_gm_data[8];
static uint32_t scan_tx_stall_ms = 0u;
static uint16_t fb_probe_idx = 0u;
static volatile uint32_t rx_fb_probe_hits = 0u;
static volatile uint16_t rx_fb_probe_ids[8];
static volatile uint8_t  rx_fb_probe_data[8][8];
static volatile uint16_t rx_fb_probe_sent_id[8];
static volatile uint16_t cur_fb_probe_id = 0u;

static volatile bool     rx_read_ok = false;
static volatile uint16_t rx_read_esc = 0u;
static volatile uint16_t rx_read_mst = 0u;
static volatile uint8_t  rx_read_reg = 0u;
static volatile uint32_t rx_read_val = 0u;

static volatile bool     rx_write_ok = false;
static volatile uint16_t rx_write_esc = 0u;
static volatile uint8_t  rx_write_reg = 0u;
static volatile uint32_t rx_write_val = 0u;

static volatile bool     rx_flash_acked = false;
static volatile bool     rx_pos_ok = false;
static volatile float    rx_pos_rad = 0.0f;

static void clear_rw_mailboxes(void)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    rx_read_ok = false;
    rx_write_ok = false;
    rx_pos_ok = false;
    __set_PRIMASK(irq);
}

static void clear_all_mailboxes(void)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    rx_found_count = 0u;
    rx_any_count = 0u;
    rx_last_id = 0u;
    rx_non_gm_count = 0u;
    rx_non_gm_id = 0u;
    rx_fb_probe_hits = 0u;
    rx_read_ok = false;
    rx_write_ok = false;
    rx_flash_acked = false;
    rx_pos_ok = false;
    __set_PRIMASK(irq);
}

static void tool_fail(const char *reason, uint32_t now)
{
    err_reason = reason;
    tool_state = TS_ERROR;
    last_log_ms = now;
    if (tool_kind == DM_TOOL_REPROG) {
        reprog_info.status = DM_TOOL_ST_ERROR;
        SEGGER_RTT_printf(0, "DM_REPROG ERROR: %s\r\n", reason);
    } else if (tool_kind == DM_TOOL_ZERO) {
        zero_info.status = DM_TOOL_ST_ERROR;
        SEGGER_RTT_printf(0, "DM_ZERO ERROR: %s\r\n", reason);
    }
}

static void print_scan_summary(void)
{
    SEGGER_RTT_printf(0, "DM_SCAN (CAN%u) FOUND %u motor(s):\r\n",
                      (unsigned)tool_bus, (unsigned)scan_info.found_count);
    for (uint8_t i = 0u; i < scan_info.found_count; ++i) {
        const dm4310_scan_entry_t *m = &scan_info.motors[i];
        int pw = 0, pf = 0, vw = 0, vf = 0, tw = 0, tf = 0;
        const char *ps = "", *vs = "", *ts = "";
        format_float_x100(m->p_max, m->pmax_ok, &pw, &pf, &ps);
        format_float_x100(m->v_max, m->vmax_ok, &vw, &vf, &vs);
        format_float_x100(m->t_max, m->tmax_ok, &tw, &tf, &ts);
        const uint16_t mst = m->mst_ok ? m->master_id : m->rx_header_id;
        SEGGER_RTT_printf(0,
            "  [%u] esc_id=0x%03x (%u) master_id=0x%03x (%u) mode=%u(%s) "
            "PMAX=%s%d.%02d VMAX=%s%d.%02d TMAX=%s%d.%02d\r\n",
            (unsigned)(i + 1u),
            (unsigned)m->esc_id, (unsigned)m->esc_id,
            (unsigned)mst, (unsigned)mst,
            (unsigned)m->ctrl_mode, m->mode_ok ? DM4310_ModeStr(m->ctrl_mode) : "N/A",
            ps, pw, pf, vs, vw, vf, ts, tw, tf);
    }
    SEGGER_RTT_WriteString(0,
        "DM_SCAN READY: Update IDs in custom_ctrl_config.h (or press 'q' in runtime mode to exit).\r\n");
}

static void print_reprog_summary(void)
{
    if (tool_state == TS_DONE) {
        SEGGER_RTT_printf(0,
            "DM_REPROG SUCCESS! old(0x%03x/0x%03x) -> new(esc=0x%03x, master=0x%03x, mode=%u(%s)) "
            "flash=%s(ack=%u). Power-cycle DM4310, set CUSTOM_DM_REPROG_ENABLE=0 & rebuild!\r\n",
            (unsigned)reprog_info.old_esc_id, (unsigned)reprog_info.old_master_id,
            (unsigned)reprog_info.verified_esc_id, (unsigned)reprog_info.verified_master_id,
            (unsigned)reprog_info.verified_mode, DM4310_ModeStr(reprog_info.verified_mode),
            reprog_info.flash_saved ? "saved" : "no", (unsigned)reprog_info.flash_acked);
    } else if (tool_state == TS_ALREADY_OK) {
        SEGGER_RTT_printf(0,
            "DM_REPROG ALREADY_OK: esc=0x%03x master=0x%03x mode=%u(%s) (Flash untouched).\r\n",
            (unsigned)reprog_info.verified_esc_id, (unsigned)reprog_info.verified_master_id,
            (unsigned)reprog_info.verified_mode, DM4310_ModeStr(reprog_info.verified_mode));
    } else if (tool_state == TS_ERROR) {
        SEGGER_RTT_printf(0,
            "DM_REPROG ERROR (%s): found=%u old=0x%03x/0x%03x active=0x%03x\r\n",
            err_reason, (unsigned)reprog_info.found_count,
            (unsigned)reprog_info.old_esc_id, (unsigned)reprog_info.old_master_id,
            (unsigned)reprog_info.active_esc_id);
    }
}

static void print_zero_summary(void)
{
    if (tool_state == TS_DONE) {
        SEGGER_RTT_printf(0,
            "DM_ZERO SUCCESS! esc=0x%03x master=0x%03x before=%d mrad -> after=%d mrad. "
            "Set CUSTOM_DM_ZERO_ENABLE=0 & rebuild!\r\n",
            (unsigned)zero_info.esc_id, (unsigned)zero_info.master_id,
            zero_info.has_before_pos ? (int)to_milli(zero_info.pos_before_rad) : 0,
            (int)to_milli(zero_info.pos_after_rad));
    } else if (tool_state == TS_ERROR) {
        SEGGER_RTT_printf(0,
            "DM_ZERO ERROR (%s): found=%u esc=0x%03x master=0x%03x\r\n",
            err_reason, (unsigned)zero_info.found_count,
            (unsigned)zero_info.esc_id, (unsigned)zero_info.master_id);
    }
}

static bool poll_read_step(uint16_t esc_id, uint8_t reg, uint32_t timeout_ms, uint8_t max_tries,
                           uint32_t now, uint32_t *out_val, uint16_t *out_master, const char *err_msg)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool ok = rx_read_ok;
    const uint16_t r_esc = rx_read_esc;
    const uint16_t r_mst = rx_read_mst;
    const uint8_t r_reg = rx_read_reg;
    const uint32_t r_val = rx_read_val;
    __set_PRIMASK(irq);

    if (cmd_pending && ok && r_esc == esc_id && r_reg == reg) {
        cmd_pending = false;
        retries = 0u;
        if (out_val != NULL) *out_val = r_val;
        if (out_master != NULL) *out_master = r_mst;
        return true;
    }
    if (!cmd_pending || (uint32_t)(now - step_ms) >= timeout_ms) {
        if (cmd_pending && retries >= max_tries) {
            if (err_msg != NULL) {
                tool_fail(err_msg, now);
            }
            return false;
        }
        clear_rw_mailboxes();
        if (DM4310_ServiceReadReg(tool_bus, esc_id, reg)) {
            cmd_pending = true;
            step_ms = now;
            retries++;
        }
    }
    return false;
}

static bool poll_write_u32_step(uint16_t esc_id, uint8_t reg, uint32_t val, bool accept_new_esc,
                                uint32_t now, const char *err_msg)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool ok = rx_write_ok;
    const uint16_t w_esc = rx_write_esc;
    const uint8_t w_reg = rx_write_reg;
    __set_PRIMASK(irq);

    const bool esc_match = (w_esc == esc_id) ||
                           (accept_new_esc && w_esc == reprog_req.new_esc_id);
    if (cmd_pending && ok && esc_match && w_reg == reg) {
        cmd_pending = false;
        retries = 0u;
        return true;
    }
    if (!cmd_pending || (uint32_t)(now - step_ms) >= TOOL_CMD_TIMEOUT_MS) {
        if (cmd_pending && retries >= 3u) {
            tool_fail(err_msg, now);
            return false;
        }
        clear_rw_mailboxes();
        if (DM4310_ServiceWriteU32(tool_bus, esc_id, reg, val)) {
            cmd_pending = true;
            step_ms = now;
            retries++;
        }
    }
    return false;
}

static bool poll_write_float_step(uint16_t esc_id, uint8_t reg, float val,
                                  uint32_t now, const char *err_msg)
{
    uint32_t bits = 0u;
    memcpy(&bits, &val, sizeof(bits));
    return poll_write_u32_step(esc_id, reg, bits, false, now, err_msg);
}

static void apply_scan_detail(dm4310_scan_entry_t *m, uint8_t reg, uint32_t val, uint16_t rx_mst)
{
    switch (reg) {
    case DM_REG_MST_ID:
        m->master_id = (uint16_t)val;
        m->rx_header_id = rx_mst;
        m->mst_ok = true;
        break;
    case DM_REG_CTRL_MODE:
        m->ctrl_mode = (uint8_t)val;
        m->mode_ok = true;
        break;
    case DM_REG_PMAX: {
        float f = 0.0f;
        memcpy(&f, &val, sizeof(f));
        if (isfinite(f) && f > 0.0f) {
            m->p_max = f;
            m->pmax_ok = true;
        }
        break;
    }
    case DM_REG_VMAX: {
        float f = 0.0f;
        memcpy(&f, &val, sizeof(f));
        if (isfinite(f) && f > 0.0f) {
            m->v_max = f;
            m->vmax_ok = true;
        }
        break;
    }
    case DM_REG_TMAX: {
        float f = 0.0f;
        memcpy(&f, &val, sizeof(f));
        if (isfinite(f) && f > 0.0f) {
            m->t_max = f;
            m->tmax_ok = true;
        }
        break;
    }
    default:
        break;
    }
}

void DM4310_ToolStartScan(uint8_t bus, uint32_t now)
{
    memset(&scan_info, 0, sizeof(scan_info));
    tool_kind = DM_TOOL_SCAN;
    tool_bus = bus;
    tool_state = TS_BOOT_WAIT;
    scan_info.status = DM_TOOL_ST_RUNNING;
    boot_ms = now;
    step_ms = now;
    last_log_ms = now;
    scan_cursor = 0u;
    motor_idx = 0u;
    reg_idx = 0u;
    retries = 0u;
    cmd_pending = false;
    clear_all_mailboxes();

    SEGGER_RTT_printf(0,
        "\r\n=== DM4310 CAN%u Read-Only ID Scanner (0x000..0x7FE, 0x33 only) ===\r\n"
        "Motors are NEVER enabled or written to Flash. Waiting %u ms...\r\n",
        (unsigned)tool_bus, (unsigned)CUSTOM_DM_STARTUP_DELAY_MS);
}

void DM4310_ToolStartReprog(uint8_t bus, const dm4310_reprog_req_t *req, uint32_t now)
{
    if (req == NULL) {
        return;
    }
    memset(&reprog_info, 0, sizeof(reprog_info));
    reprog_req = *req;
    tool_kind = DM_TOOL_REPROG;
    tool_bus = bus;
    tool_state = TS_BOOT_WAIT;
    reprog_info.status = DM_TOOL_ST_RUNNING;
    boot_ms = now;
    step_ms = now;
    last_log_ms = now;
    scan_cursor = 0u;
    disable_sent = 0u;
    retries = 0u;
    cmd_pending = false;
    precheck_master_id = 0u;
    precheck_mode = 0u;
    err_reason = "";
    clear_all_mailboxes();

    SEGGER_RTT_printf(0,
        "\r\n=== DM4310 CAN%u Service-Frame ID Reprogrammer (0x7FF) ===\r\n"
        "WARNING: Connect ONLY ONE Damiao motor on CAN%u! old=0x%04x -> new(esc=0x%03x, mst=0x%03x, mode=%u(%s), lim=%u)\r\n"
        "Waiting %u ms...\r\n",
        (unsigned)tool_bus, (unsigned)tool_bus,
        (unsigned)reprog_req.old_esc_id,
        (unsigned)reprog_req.new_esc_id, (unsigned)reprog_req.new_master_id,
        (unsigned)reprog_req.new_ctrl_mode, DM4310_ModeStr(reprog_req.new_ctrl_mode),
        (unsigned)reprog_req.write_limits,
        (unsigned)CUSTOM_DM_STARTUP_DELAY_MS);
}

void DM4310_ToolStartZero(uint8_t bus, uint16_t target_esc_id, uint32_t now)
{
    memset(&zero_info, 0, sizeof(zero_info));
    zero_info.p_max = CUSTOM_DM4310_P_MAX;
    zero_target_id = target_esc_id;
    tool_kind = DM_TOOL_ZERO;
    tool_bus = bus;
    tool_state = TS_BOOT_WAIT;
    zero_info.status = DM_TOOL_ST_RUNNING;
    boot_ms = now;
    step_ms = now;
    last_log_ms = now;
    scan_cursor = 0u;
    disable_sent = 0u;
    retries = 0u;
    cmd_pending = false;
    err_reason = "";
    clear_all_mailboxes();

    SEGGER_RTT_printf(0,
        "\r\n=== DM4310 CAN%u Set-Zero Tool (0xFE) ===\r\n"
        "Target ESC ID=0x%04x (0xFFFF=auto single motor). Waiting %u ms...\r\n",
        (unsigned)tool_bus, (unsigned)zero_target_id, (unsigned)CUSTOM_DM_STARTUP_DELAY_MS);
}

void DM4310_ToolStop(void)
{
    tool_kind = DM_TOOL_NONE;
    tool_state = TS_IDLE;
    cmd_pending = false;
    clear_all_mailboxes();
}

bool DM4310_ToolIsActive(void)
{
    return tool_kind != DM_TOOL_NONE;
}

dm4310_tool_kind_t DM4310_ToolGetKind(void)
{
    return tool_kind;
}

void DM4310_ToolOnRx(uint8_t bus, uint16_t std_id, uint8_t dlc,
                     const uint8_t data[8], uint32_t now)
{
    (void)now;
    if (tool_kind == DM_TOOL_NONE || bus != tool_bus || data == NULL) {
        return;
    }

    rx_any_count++;
    rx_last_id = std_id;
    if (std_id < 0x205u || std_id > 0x207u) {
        rx_non_gm_count++;
        rx_non_gm_id = std_id;
        for (uint8_t i = 0u; i < 8u; ++i) {
            rx_non_gm_data[i] = data[i];
        }
        if ((tool_state == TS_SCAN_FALLBACK || tool_state == TS_SCAN_FALLBACK_SETTLE) &&
            rx_fb_probe_hits < 8u) {
            const uint32_t slot = rx_fb_probe_hits++;
            rx_fb_probe_ids[slot] = std_id;
            rx_fb_probe_sent_id[slot] = cur_fb_probe_id;
            for (uint8_t i = 0u; i < 8u; ++i) {
                rx_fb_probe_data[slot][i] = data[i];
            }
        }
    }

    if ((dlc == 4u || dlc == 8u) && data[2] == DM_OP_SAVE_FLASH) {
        rx_flash_acked = true;
        return;
    }

    if (dlc != 8u) {
        return;
    }

    /* Zero 工具读取 0xCC 返回的位置状态帧 */
    if (tool_kind == DM_TOOL_ZERO &&
        (tool_state == TS_ZERO_POLL_BEFORE || tool_state == TS_ZERO_VERIFY_POS)) {
        if (zero_info.esc_id < DM_SERVICE_STD_ID &&
            (std_id == zero_info.master_id || std_id == 0u) &&
            (data[0] & 0x0Fu) == (zero_info.esc_id & 0x0Fu)) {
            dm4310_limits_t lim = {
                zero_info.p_max, CUSTOM_DM4310_V_MAX, CUSTOM_DM4310_T_MAX,
                CUSTOM_DM4310_KP_MAX, CUSTOM_DM4310_KD_MAX
            };
            dm4310_feedback_t fb;
            DM4310_UnpackFeedback(data, &lim, &fb);
            rx_pos_rad = fb.pos;
            rx_pos_ok = true;
        }
        return;
    }

    const uint16_t esc = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
    if (data[2] == DM_OP_READ_REG) {
        const uint32_t val = read_u32_le(data + 4);
        if (tool_state == TS_SCAN_LOOP || tool_state == TS_SCAN_SETTLE) {
            if (data[3] == DM_REG_ESC_ID && esc < DM_SERVICE_STD_ID && val == esc) {
                for (uint8_t i = 0u; i < rx_found_count; ++i) {
                    if (rx_found_esc[i] == esc) {
                        return;
                    }
                }
                if (rx_found_count < DM4310_SCAN_MAX_MOTORS) {
                    rx_found_esc[rx_found_count] = esc;
                    rx_found_mst[rx_found_count] = std_id;
                    rx_found_count++;
                }
            }
        } else {
            rx_read_esc = esc;
            rx_read_mst = std_id;
            rx_read_reg = data[3];
            rx_read_val = val;
            rx_read_ok = true;
        }
    } else if (data[2] == DM_OP_WRITE_REG) {
        rx_write_esc = esc;
        rx_write_reg = data[3];
        rx_write_val = read_u32_le(data + 4);
        rx_write_ok = true;
    }
}

static void start_tool_discovery(uint32_t now)
{
    clear_all_mailboxes();
    retries = 0u;
    cmd_pending = false;

    if (tool_kind == DM_TOOL_REPROG && reprog_req.old_esc_id < DM_SERVICE_STD_ID) {
        reprog_info.old_esc_id = reprog_req.old_esc_id;
        tool_state = TS_REPROG_PROBE_OLD;
        step_ms = now;
        SEGGER_RTT_printf(0, "DM_REPROG: probing specified old_esc=0x%03x...\r\n",
                          (unsigned)reprog_req.old_esc_id);
        return;
    }
    if (tool_kind == DM_TOOL_ZERO && zero_target_id < DM_SERVICE_STD_ID) {
        zero_info.esc_id = zero_target_id;
        tool_state = TS_ZERO_PROBE_TARGET;
        step_ms = now;
        SEGGER_RTT_printf(0, "DM_ZERO: probing target esc=0x%03x...\r\n",
                          (unsigned)zero_target_id);
        return;
    }

    scan_cursor = 0u;
    scan_tx_stall_ms = now;
    tool_state = TS_SCAN_LOOP;
    step_ms = now;
    SEGGER_RTT_printf(0, "DM_TOOL: scanning CAN%u IDs 0x000..0x7FE...\r\n", (unsigned)tool_bus);
}

void DM4310_ToolUpdate(uint32_t now)
{
    if (tool_kind == DM_TOOL_NONE) {
        return;
    }

    switch (tool_state) {
    case TS_BOOT_WAIT:
        if ((uint32_t)(now - boot_ms) >= CUSTOM_DM_STARTUP_DELAY_MS) {
            start_tool_discovery(now);
        }
        break;

    case TS_SCAN_LOOP: {
        bool sent_any = false;
        for (uint8_t k = 0u; k < TOOL_PROBES_PER_TICK && scan_cursor < DM_SERVICE_STD_ID; ++k) {
            if (!DM4310_ServiceReadReg(tool_bus, scan_cursor, DM_REG_ESC_ID)) {
                break;
            }
            sent_any = true;
            scan_cursor++;
            if (scan_cursor == 512u || scan_cursor == 1024u || scan_cursor == 1536u) {
                SEGGER_RTT_printf(0, "DM_TOOL: scan progress %u / %u...\r\n",
                                  (unsigned)scan_cursor, (unsigned)DM_SERVICE_STD_ID);
            }
        }
        if (sent_any) {
            scan_tx_stall_ms = now;
        } else if ((uint32_t)(now - scan_tx_stall_ms) >= 30u) {
            /* 总线无节点应答导致发送邮箱满时主动中止，防止卡死并汇报 ESR */
            CAN_BusAbortAllTx(tool_bus);
            const uint32_t esr = CAN_GetHandle(tool_bus)->Instance->ESR;
            SEGGER_RTT_printf(0,
                "DM_TOOL: CAN%u TX stalled (no ACK? ESR=0x%x LEC=%u TEC=%u), retrying in 2s...\r\n",
                (unsigned)tool_bus, (unsigned)esr,
                (unsigned)((esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos),
                (unsigned)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos));
            step_ms = now;
            tool_state = TS_RETRY_WAIT;
            break;
        }
        if (scan_cursor >= DM_SERVICE_STD_ID) {
            step_ms = now;
            tool_state = TS_SCAN_SETTLE;
        }
        break;
    }

    case TS_SCAN_SETTLE:
        if ((uint32_t)(now - step_ms) < TOOL_SCAN_SETTLE_MS) {
            break;
        }
        {
            const uint32_t irq = __get_PRIMASK();
            __disable_irq();
            const uint8_t found = rx_found_count;
            const uint32_t any_rx = rx_any_count;
            const uint32_t last_id = rx_last_id;
            const uint32_t non_gm = rx_non_gm_count;
            const uint16_t non_gm_id = rx_non_gm_id;
            uint8_t non_gm_bytes[8];
            for (uint8_t i = 0u; i < 8u; ++i) {
                non_gm_bytes[i] = rx_non_gm_data[i];
            }
            uint16_t esc_copy[DM4310_SCAN_MAX_MOTORS];
            uint16_t mst_copy[DM4310_SCAN_MAX_MOTORS];
            for (uint8_t i = 0u; i < found; ++i) {
                esc_copy[i] = rx_found_esc[i];
                mst_copy[i] = rx_found_mst[i];
            }
            __set_PRIMASK(irq);

            if (found == 0u) {
                const uint32_t esr = CAN_GetHandle(tool_bus)->Instance->ESR;
                SEGGER_RTT_printf(0,
                    "DM_TOOL: no Damiao motor on CAN%u (rx=%u non_gm=%u last=0x%03x ESR=0x%x CAN2_rx=%u)\r\n",
                    (unsigned)tool_bus, (unsigned)any_rx, (unsigned)non_gm,
                    (unsigned)last_id, (unsigned)esr, (unsigned)can2_rx_frames);
                if (non_gm > 0u) {
                    SEGGER_RTT_printf(0,
                        "  last non-GM frame: id=0x%03x data=%02x %02x %02x %02x %02x %02x %02x %02x\r\n",
                        (unsigned)non_gm_id,
                        non_gm_bytes[0], non_gm_bytes[1], non_gm_bytes[2], non_gm_bytes[3],
                        non_gm_bytes[4], non_gm_bytes[5], non_gm_bytes[6], non_gm_bytes[7]);
                }
            }

            if (tool_kind == DM_TOOL_SCAN) {
                scan_info.found_count = found;
                scan_info.any_rx_count = any_rx;
                scan_info.last_rx_id = last_id;
                if (found == 0u) {
                    SEGGER_RTT_printf(0,
                        "DM_SCAN: 0x33 scan found 0, running 0xFD/0xCC fallback probe (0x01..0x10 / 0x101..0x110 / 0x201..0x210)...\r\n");
                    fb_probe_idx = 0u;
                    rx_fb_probe_hits = 0u;
                    step_ms = now;
                    tool_state = TS_SCAN_FALLBACK;
                } else {
                    for (uint8_t i = 0u; i < found; ++i) {
                        memset(&scan_info.motors[i], 0, sizeof(scan_info.motors[i]));
                        scan_info.motors[i].esc_id = esc_copy[i];
                        scan_info.motors[i].rx_header_id = mst_copy[i];
                        scan_info.motors[i].master_id = mst_copy[i];
                    }
                    motor_idx = 0u;
                    reg_idx = 0u;
                    retries = 0u;
                    cmd_pending = false;
                    clear_rw_mailboxes();
                    tool_state = TS_SCAN_READ_DETAIL;
                }
            } else if (tool_kind == DM_TOOL_REPROG) {
                reprog_info.found_count = found;
                if (found == 0u) {
                    SEGGER_RTT_printf(0,
                        "DM_REPROG: no Damiao motor found on CAN%u, retrying in 2s...\r\n",
                        (unsigned)tool_bus);
                    step_ms = now;
                    tool_state = TS_RETRY_WAIT;
                } else if (found > 1u) {
                    tool_fail("multiple Damiao motors detected! Connect ONLY ONE motor", now);
                } else {
                    reprog_info.old_esc_id = esc_copy[0];
                    reprog_info.old_master_id = mst_copy[0];
                    SEGGER_RTT_printf(0, "DM_REPROG: FOUND old_esc=0x%03x old_master=0x%03x\r\n",
                                      (unsigned)reprog_info.old_esc_id,
                                      (unsigned)reprog_info.old_master_id);
                    disable_sent = 0u;
                    step_ms = now - 15u;
                    tool_state = TS_REPROG_DISABLE;
                }
            } else if (tool_kind == DM_TOOL_ZERO) {
                zero_info.found_count = found;
                if (found == 0u) {
                    SEGGER_RTT_printf(0,
                        "DM_ZERO: no Damiao motor found on CAN%u, retrying in 2s...\r\n",
                        (unsigned)tool_bus);
                    step_ms = now;
                    tool_state = TS_RETRY_WAIT;
                } else if (found > 1u) {
                    tool_fail("multiple motors detected! Connect ONLY ONE or specify target ESC_ID", now);
                } else {
                    zero_info.esc_id = esc_copy[0];
                    zero_info.master_id = mst_copy[0];
                    SEGGER_RTT_printf(0, "DM_ZERO: FOUND esc=0x%03x master=0x%03x\r\n",
                                      (unsigned)zero_info.esc_id, (unsigned)zero_info.master_id);
                    retries = 0u;
                    cmd_pending = false;
                    clear_rw_mailboxes();
                    tool_state = TS_ZERO_READ_PMAX;
                }
            }
        }
        break;

    case TS_SCAN_FALLBACK:
        if ((uint32_t)(now - step_ms) < 5u) {
            break;
        }
        /* 依次探测: 0..15 -> 0xFD on 0x01..0x10 (MIT)
         *          16..31 -> 0xFD on 0x101..0x110 (POS_VEL)
         *          32..47 -> 0xFD on 0x201..0x210 (VEL)
         *          48..63 -> 0x7FF 0xCC (4B) on 0x01..0x10
         *          64..79 -> 0x7FF 0xCC (8B) on 0x01..0x10 */
        if (fb_probe_idx < 80u) {
            bool ok = false;
            if (fb_probe_idx < 16u) {
                const uint16_t id = (uint16_t)(1u + fb_probe_idx);
                cur_fb_probe_id = id;
                ok = DM4310_SendDisable(tool_bus, id);
            } else if (fb_probe_idx < 32u) {
                const uint16_t id = (uint16_t)(0x101u + (fb_probe_idx - 16u));
                cur_fb_probe_id = id;
                ok = DM4310_SendDisable(tool_bus, id);
            } else if (fb_probe_idx < 48u) {
                const uint16_t id = (uint16_t)(0x201u + (fb_probe_idx - 32u));
                cur_fb_probe_id = id;
                ok = DM4310_SendDisable(tool_bus, id);
            } else if (fb_probe_idx < 64u) {
                const uint16_t id = (uint16_t)(1u + (fb_probe_idx - 48u));
                cur_fb_probe_id = (uint16_t)(0x800u | id);
                ok = DM4310_ServicePollStatus(tool_bus, id, false);
            } else {
                const uint16_t id = (uint16_t)(1u + (fb_probe_idx - 64u));
                cur_fb_probe_id = (uint16_t)(0x900u | id);
                ok = DM4310_ServicePollStatus(tool_bus, id, true);
            }
            if (ok) {
                fb_probe_idx++;
                step_ms = now;
            }
        } else {
            step_ms = now;
            tool_state = TS_SCAN_FALLBACK_SETTLE;
        }
        break;

    case TS_SCAN_FALLBACK_SETTLE:
        if ((uint32_t)(now - step_ms) < 50u) {
            break;
        }
        {
            const uint32_t irq = __get_PRIMASK();
            __disable_irq();
            const uint32_t hits = rx_fb_probe_hits;
            uint16_t r_ids[8], s_ids[8];
            uint8_t r_data[8][8];
            for (uint32_t i = 0u; i < hits && i < 8u; ++i) {
                r_ids[i] = rx_fb_probe_ids[i];
                s_ids[i] = rx_fb_probe_sent_id[i];
                for (uint8_t b = 0u; b < 8u; ++b) {
                    r_data[i][b] = rx_fb_probe_data[i][b];
                }
            }
            __set_PRIMASK(irq);

            if (hits > 0u) {
                SEGGER_RTT_printf(0, "DM_FALLBACK FOUND %u reply frame(s)!\r\n", (unsigned)hits);
                for (uint32_t i = 0u; i < hits && i < 8u; ++i) {
                    SEGGER_RTT_printf(0,
                        "  [%u] probe=0x%03x -> rx_id=0x%03x data=%02x %02x %02x %02x %02x %02x %02x %02x\r\n",
                        (unsigned)(i + 1u), (unsigned)s_ids[i], (unsigned)r_ids[i],
                        r_data[i][0], r_data[i][1], r_data[i][2], r_data[i][3],
                        r_data[i][4], r_data[i][5], r_data[i][6], r_data[i][7]);
                }
            } else {
                const uint32_t esr = CAN_GetHandle(tool_bus)->Instance->ESR;
                SEGGER_RTT_printf(0,
                    "DM_FALLBACK: 0 replies to 0xFD/0xCC (ESR=0x%x CAN1_rx=%u CAN2_rx=%u), retrying in 2s...\r\n",
                    (unsigned)esr, (unsigned)can1_rx_frames, (unsigned)can2_rx_frames);
            }
            step_ms = now;
            tool_state = TS_RETRY_WAIT;
        }
        break;

    case TS_RETRY_WAIT:
        if ((uint32_t)(now - step_ms) >= TOOL_RETRY_DELAY_MS) {
            start_tool_discovery(now);
        }
        break;

    case TS_SCAN_READ_DETAIL: {
        if (motor_idx >= scan_info.found_count) {
            scan_info.status = DM_TOOL_ST_DONE;
            tool_state = TS_DONE;
            last_log_ms = now;
            print_scan_summary();
            break;
        }
        dm4310_scan_entry_t *m = &scan_info.motors[motor_idx];
        const uint8_t reg = k_scan_detail_regs[reg_idx];
        uint32_t val = 0u;
        uint16_t mst = 0u;

        bool advance = false;
        if (poll_read_step(m->esc_id, reg, TOOL_CMD_TIMEOUT_MS, 2u, now, &val, &mst, NULL)) {
            apply_scan_detail(m, reg, val, mst);
            advance = true;
        } else if (cmd_pending && retries >= 2u && (uint32_t)(now - step_ms) >= TOOL_CMD_TIMEOUT_MS) {
            cmd_pending = false;
            retries = 0u;
            advance = true;
        }

        if (advance) {
            reg_idx++;
            if (reg_idx >= (uint8_t)(sizeof(k_scan_detail_regs) / sizeof(k_scan_detail_regs[0]))) {
                reg_idx = 0u;
                motor_idx++;
            }
        }
        break;
    }

    /* -------- Reprog FSM -------- */
    case TS_REPROG_PROBE_OLD: {
        uint32_t val = 0u;
        uint16_t mst = 0u;
        if (poll_read_step(reprog_req.old_esc_id, DM_REG_ESC_ID, TOOL_CMD_TIMEOUT_MS, 3u,
                           now, &val, &mst, NULL)) {
            reprog_info.found_count = 1u;
            reprog_info.old_esc_id = reprog_req.old_esc_id;
            reprog_info.old_master_id = mst;
            SEGGER_RTT_printf(0, "DM_REPROG: online old_esc=0x%03x old_master=0x%03x\r\n",
                              (unsigned)reprog_info.old_esc_id, (unsigned)reprog_info.old_master_id);
            disable_sent = 0u;
            step_ms = now - 15u;
            tool_state = TS_REPROG_DISABLE;
        } else if (cmd_pending && retries >= 3u && (uint32_t)(now - step_ms) >= TOOL_CMD_TIMEOUT_MS) {
            SEGGER_RTT_printf(0, "DM_REPROG: old_esc=0x%03x no reply, retrying in 2s...\r\n",
                              (unsigned)reprog_req.old_esc_id);
            cmd_pending = false;
            retries = 0u;
            step_ms = now;
            tool_state = TS_RETRY_WAIT;
        }
        break;
    }

    case TS_REPROG_DISABLE:
        if (disable_sent > 0u && (uint32_t)(now - step_ms) < 15u) {
            break;
        }
        if (DM4310_SendDisable(tool_bus, reprog_info.old_esc_id)) {
            step_ms = now;
            if (++disable_sent >= 3u) {
                retries = 0u;
                cmd_pending = false;
                tool_state = TS_REPROG_PRECHECK_MODE;
            }
        }
        break;

    case TS_REPROG_PRECHECK_MODE: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.old_esc_id, DM_REG_CTRL_MODE, TOOL_CMD_TIMEOUT_MS, 3u,
                           now, &val, NULL, "precheck CTRL_MODE timeout")) {
            precheck_mode = (uint8_t)val;
            tool_state = TS_REPROG_PRECHECK_MST;
        }
        break;
    }

    case TS_REPROG_PRECHECK_MST: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.old_esc_id, DM_REG_MST_ID, TOOL_CMD_TIMEOUT_MS, 3u,
                           now, &val, NULL, "precheck MST_ID timeout")) {
            precheck_master_id = val;
            if (!reprog_req.write_limits &&
                reprog_info.old_esc_id == reprog_req.new_esc_id &&
                precheck_master_id == reprog_req.new_master_id &&
                precheck_mode == reprog_req.new_ctrl_mode) {
                reprog_info.active_esc_id = reprog_info.old_esc_id;
                reprog_info.verified_esc_id = reprog_info.old_esc_id;
                reprog_info.verified_master_id = (uint16_t)precheck_master_id;
                reprog_info.verified_mode = precheck_mode;
                reprog_info.flash_saved = false;
                reprog_info.status = DM_TOOL_ST_ALREADY_OK;
                tool_state = TS_ALREADY_OK;
                last_log_ms = now;
                print_reprog_summary();
            } else {
                SEGGER_RTT_printf(0,
                    "DM_REPROG: current mode=%u mst=0x%03x esc=0x%03x -> writing new params...\r\n",
                    (unsigned)precheck_mode, (unsigned)precheck_master_id,
                    (unsigned)reprog_info.old_esc_id);
                tool_state = TS_REPROG_WRITE_MODE;
            }
        }
        break;
    }

    case TS_REPROG_WRITE_MODE:
        if (poll_write_u32_step(reprog_info.old_esc_id, DM_REG_CTRL_MODE, reprog_req.new_ctrl_mode,
                                false, now, "write CTRL_MODE timeout")) {
            tool_state = TS_REPROG_WRITE_MST;
        }
        break;

    case TS_REPROG_WRITE_MST:
        if (poll_write_u32_step(reprog_info.old_esc_id, DM_REG_MST_ID, reprog_req.new_master_id,
                                false, now, "write MST_ID timeout")) {
            tool_state = reprog_req.write_limits ? TS_REPROG_WRITE_PMAX : TS_REPROG_WRITE_ESC;
        }
        break;

    case TS_REPROG_WRITE_PMAX:
        if (poll_write_float_step(reprog_info.old_esc_id, DM_REG_PMAX, reprog_req.p_max,
                                  now, "write PMAX timeout")) {
            tool_state = TS_REPROG_WRITE_VMAX;
        }
        break;

    case TS_REPROG_WRITE_VMAX:
        if (poll_write_float_step(reprog_info.old_esc_id, DM_REG_VMAX, reprog_req.v_max,
                                  now, "write VMAX timeout")) {
            tool_state = TS_REPROG_WRITE_TMAX;
        }
        break;

    case TS_REPROG_WRITE_TMAX:
        if (poll_write_float_step(reprog_info.old_esc_id, DM_REG_TMAX, reprog_req.t_max,
                                  now, "write TMAX timeout")) {
            tool_state = TS_REPROG_WRITE_ESC;
        }
        break;

    case TS_REPROG_WRITE_ESC:
        if (poll_write_u32_step(reprog_info.old_esc_id, DM_REG_ESC_ID, reprog_req.new_esc_id,
                                true, now, "write ESC_ID timeout")) {
            step_ms = now;
            tool_state = TS_REPROG_PROBE_SETTLE;
        }
        break;

    case TS_REPROG_PROBE_SETTLE:
        if ((uint32_t)(now - step_ms) >= 30u) {
            retries = 0u;
            cmd_pending = false;
            tool_state = TS_REPROG_PROBE_NEW;
        }
        break;

    case TS_REPROG_PROBE_NEW: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_req.new_esc_id, DM_REG_ESC_ID, TOOL_PROBE_TIMEOUT_MS, 2u,
                           now, &val, NULL, NULL) && val == reprog_req.new_esc_id) {
            reprog_info.active_esc_id = reprog_req.new_esc_id;
            tool_state = TS_REPROG_SAVE_FLASH;
        } else if (cmd_pending && retries >= 2u && (uint32_t)(now - step_ms) >= TOOL_PROBE_TIMEOUT_MS) {
            cmd_pending = false;
            retries = 0u;
            if (reprog_info.old_esc_id != reprog_req.new_esc_id) {
                tool_state = TS_REPROG_PROBE_OLD_AFTER;
            } else {
                tool_fail("motor unresponsive after write", now);
            }
        }
        break;
    }

    case TS_REPROG_PROBE_OLD_AFTER: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.old_esc_id, DM_REG_ESC_ID, TOOL_PROBE_TIMEOUT_MS, 2u,
                           now, &val, NULL, "motor unresponsive on both new and old ID")) {
            reprog_info.active_esc_id = reprog_info.old_esc_id;
            tool_state = TS_REPROG_SAVE_FLASH;
        }
        break;
    }

    case TS_REPROG_SAVE_FLASH:
        if (DM4310_ServiceSaveFlash(tool_bus, reprog_info.active_esc_id)) {
            reprog_info.flash_saved = true;
            step_ms = now;
            tool_state = TS_REPROG_SAVE_WAIT;
            SEGGER_RTT_printf(0, "DM_REPROG: sent 0xAA Flash save to 0x%03x, waiting %u ms...\r\n",
                              (unsigned)reprog_info.active_esc_id, (unsigned)TOOL_FLASH_WAIT_MS);
        }
        break;

    case TS_REPROG_SAVE_WAIT:
        if ((uint32_t)(now - step_ms) >= TOOL_FLASH_WAIT_MS) {
            const uint32_t irq = __get_PRIMASK();
            __disable_irq();
            reprog_info.flash_acked = rx_flash_acked;
            __set_PRIMASK(irq);
            retries = 0u;
            cmd_pending = false;
            tool_state = TS_REPROG_VERIFY_ESC;
        }
        break;

    case TS_REPROG_VERIFY_ESC: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.active_esc_id, DM_REG_ESC_ID, TOOL_PROBE_TIMEOUT_MS, 3u,
                           now, &val, NULL, "verify ESC_ID timeout")) {
            reprog_info.verified_esc_id = (uint16_t)val;
            tool_state = TS_REPROG_VERIFY_MST;
        }
        break;
    }

    case TS_REPROG_VERIFY_MST: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.active_esc_id, DM_REG_MST_ID, TOOL_PROBE_TIMEOUT_MS, 3u,
                           now, &val, NULL, "verify MST_ID timeout")) {
            reprog_info.verified_master_id = (uint16_t)val;
            tool_state = TS_REPROG_VERIFY_MODE;
        }
        break;
    }

    case TS_REPROG_VERIFY_MODE: {
        uint32_t val = 0u;
        if (poll_read_step(reprog_info.active_esc_id, DM_REG_CTRL_MODE, TOOL_PROBE_TIMEOUT_MS, 3u,
                           now, &val, NULL, "verify CTRL_MODE timeout")) {
            reprog_info.verified_mode = (uint8_t)val;
            if (reprog_info.verified_esc_id == reprog_req.new_esc_id &&
                reprog_info.verified_master_id == reprog_req.new_master_id &&
                reprog_info.verified_mode == reprog_req.new_ctrl_mode) {
                reprog_info.status = DM_TOOL_ST_DONE;
                tool_state = TS_DONE;
                last_log_ms = now;
                print_reprog_summary();
            } else {
                tool_fail("verify readback mismatch", now);
            }
        }
        break;
    }

    /* -------- Zero FSM -------- */
    case TS_ZERO_PROBE_TARGET: {
        uint32_t val = 0u;
        uint16_t mst = 0u;
        if (poll_read_step(zero_target_id, DM_REG_ESC_ID, TOOL_CMD_TIMEOUT_MS, 3u,
                           now, &val, &mst, NULL) && val == zero_target_id) {
            zero_info.found_count = 1u;
            zero_info.esc_id = zero_target_id;
            zero_info.master_id = mst;
            tool_state = TS_ZERO_READ_PMAX;
        } else if (cmd_pending && retries >= 3u && (uint32_t)(now - step_ms) >= TOOL_CMD_TIMEOUT_MS) {
            SEGGER_RTT_printf(0, "DM_ZERO: target esc=0x%03x no reply, retrying in 2s...\r\n",
                              (unsigned)zero_target_id);
            cmd_pending = false;
            retries = 0u;
            step_ms = now;
            tool_state = TS_RETRY_WAIT;
        }
        break;
    }

    case TS_ZERO_READ_PMAX: {
        uint32_t val = 0u;
        if (poll_read_step(zero_info.esc_id, DM_REG_PMAX, TOOL_CMD_TIMEOUT_MS, 3u,
                           now, &val, NULL, NULL)) {
            float f = 0.0f;
            memcpy(&f, &val, sizeof(f));
            if (isfinite(f) && f > 0.0f) {
                zero_info.p_max = f;
            }
            disable_sent = 0u;
            step_ms = now - 15u;
            tool_state = TS_ZERO_DISABLE;
        } else if (cmd_pending && retries >= 3u && (uint32_t)(now - step_ms) >= TOOL_CMD_TIMEOUT_MS) {
            cmd_pending = false;
            retries = 0u;
            disable_sent = 0u;
            step_ms = now - 15u;
            tool_state = TS_ZERO_DISABLE;
        }
        break;
    }

    case TS_ZERO_DISABLE:
        if (disable_sent > 0u && (uint32_t)(now - step_ms) < 15u) {
            break;
        }
        if (DM4310_SendDisable(tool_bus, zero_info.esc_id)) {
            step_ms = now;
            if (++disable_sent >= 3u) {
                retries = 0u;
                cmd_pending = false;
                clear_rw_mailboxes();
                tool_state = TS_ZERO_POLL_BEFORE;
            }
        }
        break;

    case TS_ZERO_POLL_BEFORE: {
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        const bool ok = rx_pos_ok;
        const float pos = rx_pos_rad;
        __set_PRIMASK(irq);

        if (cmd_pending && ok) {
            zero_info.pos_before_rad = pos;
            zero_info.has_before_pos = true;
            cmd_pending = false;
            retries = 0u;
            step_ms = now;
            tool_state = TS_ZERO_SEND_FE;
            break;
        }
        if (!cmd_pending || (uint32_t)(now - step_ms) >= TOOL_PROBE_TIMEOUT_MS) {
            if (cmd_pending && retries >= 3u) {
                cmd_pending = false;
                retries = 0u;
                step_ms = now;
                tool_state = TS_ZERO_SEND_FE;
                break;
            }
            clear_rw_mailboxes();
            if (DM4310_ServicePollStatus(tool_bus, zero_info.esc_id, (retries & 1u) != 0u)) {
                cmd_pending = true;
                step_ms = now;
                retries++;
            }
        }
        break;
    }

    case TS_ZERO_SEND_FE:
        if ((uint32_t)(now - step_ms) < 30u) {
            break;
        }
        if (!zero_info.zero_sent && DM4310_SendSaveZero(tool_bus, zero_info.esc_id)) {
            zero_info.zero_sent = true;
            step_ms = now;
            clear_rw_mailboxes();
            tool_state = TS_ZERO_WAIT;
            SEGGER_RTT_printf(0, "DM_ZERO: sent 0xFE to esc=0x%03x, waiting %u ms...\r\n",
                              (unsigned)zero_info.esc_id, (unsigned)TOOL_FLASH_WAIT_MS);
        }
        break;

    case TS_ZERO_WAIT:
        if ((uint32_t)(now - step_ms) >= TOOL_FLASH_WAIT_MS) {
            retries = 0u;
            cmd_pending = false;
            clear_rw_mailboxes();
            tool_state = TS_ZERO_VERIFY_POS;
        }
        break;

    case TS_ZERO_VERIFY_POS: {
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        const bool ok = rx_pos_ok;
        const float pos = rx_pos_rad;
        __set_PRIMASK(irq);

        if (cmd_pending && ok) {
            zero_info.pos_after_rad = pos;
            zero_info.has_after_pos = true;
            cmd_pending = false;
            retries = 0u;
            if (fabsf(zero_info.pos_after_rad) < TOOL_ZERO_VERIFY_TOL) {
                zero_info.status = DM_TOOL_ST_DONE;
                tool_state = TS_DONE;
                last_log_ms = now;
                print_zero_summary();
            } else {
                tool_fail("position readback non-zero after 0xFE", now);
            }
            break;
        }
        if (!cmd_pending || (uint32_t)(now - step_ms) >= TOOL_PROBE_TIMEOUT_MS) {
            if (cmd_pending && retries >= 4u) {
                tool_fail("verify position readback timeout", now);
                break;
            }
            clear_rw_mailboxes();
            if (DM4310_ServicePollStatus(tool_bus, zero_info.esc_id, (retries & 1u) != 0u)) {
                cmd_pending = true;
                step_ms = now;
                retries++;
            }
        }
        break;
    }

    case TS_DONE:
    case TS_ALREADY_OK:
    case TS_ERROR:
    default:
        if ((uint32_t)(now - last_log_ms) >= TOOL_LOG_PERIOD_MS) {
            last_log_ms = now;
            if (tool_kind == DM_TOOL_SCAN) {
                print_scan_summary();
            } else if (tool_kind == DM_TOOL_REPROG) {
                print_reprog_summary();
            } else if (tool_kind == DM_TOOL_ZERO) {
                print_zero_summary();
            }
        }
        break;
    }
}

bool DM4310_ToolGetScanInfo(dm4310_scan_info_t *out)
{
    if (out == NULL) return false;
    *out = scan_info;
    return true;
}

bool DM4310_ToolGetReprogInfo(dm4310_reprog_info_t *out)
{
    if (out == NULL) return false;
    *out = reprog_info;
    return true;
}

bool DM4310_ToolGetZeroInfo(dm4310_zero_info_t *out)
{
    if (out == NULL) return false;
    *out = zero_info;
    return true;
}
