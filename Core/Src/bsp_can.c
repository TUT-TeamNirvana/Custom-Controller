#include "bsp_can.h"

volatile gm3510_measure_t gm3510_motors[GM3510_MAX_MOTOR_COUNT] = {0};
volatile uint32_t can1_rx_frames;
volatile uint32_t can1_last_rx_id;
volatile uint32_t can1_motor_mask;
volatile uint32_t can2_rx_frames;
volatile uint32_t can2_last_rx_id;

static volatile bsp_can_std_rx_cb_t dm_rx_cb = NULL;

CAN_HandleTypeDef *CAN_GetHandle(uint8_t bus)
{
    return (bus == CUSTOM_BUS_CAN2) ? &hcan2 : &hcan1;
}

void BSP_CAN_RegisterDmRxCallback(bsp_can_std_rx_cb_t cb)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    dm_rx_cb = cb;
    __set_PRIMASK(primask);
}

void CAN_ConfigGM3510Filter(CAN_HandleTypeDef *hcan, uint32_t bank)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterIdHigh         = (uint32_t)(GM3510_FB_STD_ID_BASE + 1u) << 5;
    filter.FilterIdLow          = (uint32_t)(GM3510_FB_STD_ID_BASE + 2u) << 5;
    filter.FilterMaskIdHigh     = (uint32_t)(GM3510_FB_STD_ID_BASE + 3u) << 5;
    filter.FilterMaskIdLow      = (uint32_t)(GM3510_FB_STD_ID_BASE + 1u) << 5;
    filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    filter.FilterScale          = CAN_FILTERSCALE_16BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14u;
    filter.FilterBank           = bank;
    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK) {
        Error_Handler();
    }
}

void CAN_ConfigAcceptAllFilter(CAN_HandleTypeDef *hcan, uint32_t bank)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterIdHigh         = 0x0000u;
    filter.FilterIdLow          = 0x0000u;
    filter.FilterMaskIdHigh     = 0x0000u;
    filter.FilterMaskIdLow      = 0x0000u;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14u;
    filter.FilterBank           = bank;
    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK) {
        Error_Handler();
    }
}

void CAN_StartAllConfiguredBuses(void)
{
    const uint32_t can_notifications =
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
        CAN_IT_ERROR | CAN_IT_LAST_ERROR_CODE |
        CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF;

    /* 全接收滤波器：兼容 GM3510 (0x205..0x207) 与未知 ID 达妙 4310 任意 Master ID */
    CAN_ConfigAcceptAllFilter(&hcan1, 0u);
    if (HAL_CAN_ActivateNotification(&hcan1, can_notifications) != HAL_OK ||
        HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }

    /* CAN2 Bank 14（SlaveStartFilterBank=14），支持双总线灵活切换 */
    CAN_ConfigAcceptAllFilter(&hcan2, 14u);
    if (HAL_CAN_ActivateNotification(&hcan2, can_notifications) != HAL_OK ||
        HAL_CAN_Start(&hcan2) != HAL_OK) {
        Error_Handler();
    }
}

static void parse_gm3510_frame(uint16_t std_id, const uint8_t data[8], uint32_t now)
{
    if (std_id <= GM3510_FB_STD_ID_BASE ||
        std_id > GM3510_FB_STD_ID_BASE + GM3510_MAX_MOTOR_COUNT) {
        return;
    }

    const uint32_t idx = (uint32_t)(std_id - GM3510_FB_STD_ID_BASE - 1u);
    volatile gm3510_measure_t *motor = &gm3510_motors[idx];

    const uint16_t angle = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    if (angle >= GM3510_ENCODER_COUNTS) {
        return;
    }

    can1_motor_mask |= (1u << idx);

    /* GM3510 空载最高 1200 RPM (20 r/s)，20 ms 内转角 < 0.4 圈，无半圈歧义 */
    if (motor->msg_cnt == 0u || (uint32_t)(now - motor->last_rx_ms) >= 20u) {
        motor->total_encoder = 0;
        motor->position_epoch++;
    } else {
        int32_t delta = (int32_t)angle - (int32_t)motor->angle;
        if (delta > (int32_t)(GM3510_ENCODER_COUNTS / 2u)) {
            delta -= (int32_t)GM3510_ENCODER_COUNTS;
        } else if (delta < -(int32_t)(GM3510_ENCODER_COUNTS / 2u)) {
            delta += (int32_t)GM3510_ENCODER_COUNTS;
        }
        motor->total_encoder += delta;
    }

    motor->angle = angle;
    motor->torque_raw = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    motor->last_rx_ms = now;
    motor->msg_cnt++;
}

static void drain_can_fifo(CAN_HandleTypeDef *hcan, uint32_t fifo)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    const uint8_t bus = (hcan->Instance == CAN2) ? CUSTOM_BUS_CAN2 : CUSTOM_BUS_CAN1;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, fifo) > 0u) {
        if (HAL_CAN_GetRxMessage(hcan, fifo, &header, data) != HAL_OK) {
            return;
        }

        const uint32_t raw_id = (header.IDE == CAN_ID_STD) ? header.StdId : header.ExtId;
        if (bus == CUSTOM_BUS_CAN1) {
            can1_rx_frames++;
            can1_last_rx_id = raw_id;
        } else {
            can2_rx_frames++;
            can2_last_rx_id = raw_id;
        }

        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA) {
            continue;
        }

        const uint32_t now = HAL_GetTick();
        const uint16_t std_id = (uint16_t)header.StdId;
        const uint8_t dlc = (uint8_t)header.DLC;

        /* 1) GM3510 反馈解析（在配置的 GM3510 总线上） */
        if (bus == CUSTOM_GM3510_CAN_BUS && dlc == 8u) {
            parse_gm3510_frame(std_id, data, now);
        }

        /* 2) 达妙 4310 反馈与 0x7FF 服务帧回复分发 */
        bsp_can_std_rx_cb_t cb = dm_rx_cb;
        if (cb != NULL) {
            cb(bus, std_id, dlc, data, now);
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    drain_can_fifo(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    drain_can_fifo(hcan, CAN_RX_FIFO1);
}

HAL_StatusTypeDef CAN_SendStdDataDlc(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t dlc,
                                     const uint8_t *data, uint32_t *mailbox)
{
    if (hcan == NULL || data == NULL || dlc > 8u) {
        return HAL_ERROR;
    }
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0u) {
        return HAL_BUSY;
    }
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = id;
    header.IDE   = CAN_ID_STD;
    header.RTR   = CAN_RTR_DATA;
    header.DLC   = dlc;
    uint32_t local_mb = 0u;
    return HAL_CAN_AddTxMessage(hcan, &header, (uint8_t *)data,
                                mailbox != NULL ? mailbox : &local_mb);
}

HAL_StatusTypeDef CAN_SendStdData(CAN_HandleTypeDef *hcan, uint16_t id,
                                  const uint8_t data[8], uint32_t *mailbox)
{
    return CAN_SendStdDataDlc(hcan, id, 8u, data, mailbox);
}

bool CAN_BusSendStd(uint8_t bus, uint16_t id, uint8_t dlc, const uint8_t *data)
{
    uint32_t mailbox = 0u;
    return CAN_SendStdDataDlc(CAN_GetHandle(bus), id, dlc, data, &mailbox) == HAL_OK;
}

void CAN_BusAbortAllTx(uint8_t bus)
{
    CAN_HandleTypeDef *hcan = CAN_GetHandle(bus);
    (void)HAL_CAN_AbortTxRequest(hcan, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

bool CAN_BusIsBusOff(uint8_t bus)
{
    CAN_HandleTypeDef *hcan = CAN_GetHandle(bus);
    return (hcan->Instance->ESR & CAN_ESR_BOFF) != 0u;
}

void CAN_BusRecover(uint8_t bus)
{
    CAN_HandleTypeDef *hcan = CAN_GetHandle(bus);
    if (HAL_CAN_Stop(hcan) == HAL_OK) {
        (void)HAL_CAN_Start(hcan);
    }
}

HAL_StatusTypeDef GM3510_SendVoltages(CAN_HandleTypeDef *hcan,
                                      const int16_t voltages[GM3510_MAX_MOTOR_COUNT])
{
    uint8_t data[8] = {0};
    uint32_t mailbox = 0u;

    for (unsigned i = 0u; i < GM3510_MAX_MOTOR_COUNT; ++i) {
        int32_t v = voltages[i];
        if (v > GM3510_VOLTAGE_MAX) {
            v = GM3510_VOLTAGE_MAX;
        } else if (v < -GM3510_VOLTAGE_MAX) {
            v = -GM3510_VOLTAGE_MAX;
        }
        const uint16_t raw = (uint16_t)(int16_t)v;
        data[2u * i]      = (uint8_t)(raw >> 8);
        data[2u * i + 1u] = (uint8_t)(raw & 0xFFu);
    }
    data[6] = 0u;
    data[7] = 0u;

    return CAN_SendStdData(hcan, GM3510_CMD_STD_ID, data, &mailbox);
}

HAL_StatusTypeDef GM3510_SendVoltage(CAN_HandleTypeDef *hcan, uint8_t id, int16_t voltage)
{
    if (id < 1u || id > GM3510_MAX_MOTOR_COUNT) {
        return HAL_ERROR;
    }
    int16_t voltages[GM3510_MAX_MOTOR_COUNT] = {0, 0, 0};
    voltages[id - 1u] = voltage;
    return GM3510_SendVoltages(hcan, voltages);
}
