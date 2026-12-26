#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "can.h"
#include "custom_ctrl_config.h"
#include <stdbool.h>
#include <stdint.h>

/* RoboMaster GM3510 CAN 协议常量（官方手册 V1.0） */
#define GM3510_CMD_STD_ID        0x1FFu
#define GM3510_FB_STD_ID_BASE    0x204u /* 反馈帧 ID = 0x204 + 电调 ID（1..3 -> 0x205..0x207） */
#define GM3510_MAX_MOTOR_COUNT   3u
#define GM3510_ENCODER_COUNTS    8192u  /* 绝对机械角度范围 0..8191 */
#define GM3510_VOLTAGE_MAX       29000  /* 电压给定有效范围 -29000..+29000 */

typedef struct {
    uint16_t angle;          /* DATA[0..1]: 机械角度 (0..8191) */
    int64_t total_encoder;   /* 相对累计编码器计数（8192/圈） */
    uint32_t position_epoch; /* 反馈中断超过 20 ms 时自增，提示重新基准 */
    int16_t torque_raw;      /* DATA[2..3]: 实际输出转矩（原始有符号 16 位） */
    uint32_t msg_cnt;        /* 累计接收帧数 */
    uint32_t last_rx_ms;     /* 最近一次接收时间戳 (HAL_GetTick) */
} gm3510_measure_t;

/* 标准数据帧 RX 回调（在 CAN RX ISR 中调用，用于转发给达妙 4310 驱动与服务帧工具） */
typedef void (*bsp_can_std_rx_cb_t)(uint8_t bus, uint16_t std_id, uint8_t dlc,
                                    const uint8_t data[8], uint32_t now_ms);

/* 索引 0..2 对应 GM3510 物理电调 ID 1..3（反馈帧 0x205..0x207） */
extern volatile gm3510_measure_t gm3510_motors[GM3510_MAX_MOTOR_COUNT];

/* CAN1 / CAN2 接收诊断计数 */
extern volatile uint32_t can1_rx_frames;
extern volatile uint32_t can1_last_rx_id;
extern volatile uint32_t can1_motor_mask; /* bit0=ID1, bit1=ID2, bit2=ID3 */
extern volatile uint32_t can2_rx_frames;
extern volatile uint32_t can2_last_rx_id;

/* 总线句柄与初始化 */
CAN_HandleTypeDef *CAN_GetHandle(uint8_t bus);
void CAN_ConfigGM3510Filter(CAN_HandleTypeDef *hcan, uint32_t bank);
void CAN_ConfigAcceptAllFilter(CAN_HandleTypeDef *hcan, uint32_t bank);
void CAN_StartAllConfiguredBuses(void);

/* 注册达妙 / 通用标准帧 RX 回调 */
void BSP_CAN_RegisterDmRxCallback(bsp_can_std_rx_cb_t cb);

/* 底层标准帧发送与总线管理 */
HAL_StatusTypeDef CAN_SendStdDataDlc(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t dlc,
                                     const uint8_t *data, uint32_t *mailbox);
HAL_StatusTypeDef CAN_SendStdData(CAN_HandleTypeDef *hcan, uint16_t id,
                                  const uint8_t data[8], uint32_t *mailbox);
bool CAN_BusSendStd(uint8_t bus, uint16_t id, uint8_t dlc, const uint8_t *data);
void CAN_BusAbortAllTx(uint8_t bus);
bool CAN_BusIsBusOff(uint8_t bus);
void CAN_BusRecover(uint8_t bus);

/* GM3510 控制帧下发（voltages[0..2] 对应物理 ID 1..3） */
HAL_StatusTypeDef GM3510_SendVoltages(CAN_HandleTypeDef *hcan,
                                      const int16_t voltages[GM3510_MAX_MOTOR_COUNT]);
HAL_StatusTypeDef GM3510_SendVoltage(CAN_HandleTypeDef *hcan, uint8_t id, int16_t voltage);

#endif /* BSP_CAN_H */
