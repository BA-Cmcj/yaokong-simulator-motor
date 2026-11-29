/* 主机测试桩：fdcan.h
 *
 * 只提供 PC 上跑 motors.c 需要的 FDCAN 类型和函数声明，
 * 具体实现在 sim_main.c 里（发送记录 + 接收队列）。 */
#ifndef __FDCAN_H
#define __FDCAN_H

#include "main.h"

typedef struct { uint32_t PSR; } FDCAN_TypeDef;

#define HAL_FDCAN_STATE_BUSY   2U
#define FDCAN_PSR_BO           (1UL << 7)

#define FDCAN_STANDARD_ID      0U
#define FDCAN_DATA_FRAME       0U
#define FDCAN_DLC_BYTES_8      8U
#define FDCAN_ESI_ACTIVE       0U
#define FDCAN_BRS_OFF          0U
#define FDCAN_CLASSIC_CAN      0U
#define FDCAN_NO_TX_EVENTS     0U

#define FDCAN_FILTER_MASK        2U
#define FDCAN_FILTER_TO_RXFIFO0  1U
#define FDCAN_REJECT             2U
#define FDCAN_REJECT_REMOTE      1U

#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE  (1UL << 0)
#define FDCAN_RX_FIFO0                 (1UL << 4)

typedef struct
{
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct
{
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t RxFrameType;
    uint32_t DataLength;
} FDCAN_RxHeaderTypeDef;

typedef struct
{
    uint32_t IdType;
    uint32_t FilterIndex;
    uint32_t FilterType;
    uint32_t FilterConfig;
    uint32_t FilterID1;
    uint32_t FilterID2;
    uint32_t RxBufferIndex;
    uint32_t IsCalibrationMsg;
} FDCAN_FilterTypeDef;

typedef struct
{
    FDCAN_TypeDef *Instance;
    uint32_t       State;
} FDCAN_HandleTypeDef;

extern FDCAN_HandleTypeDef hfdcan1;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t ns, uint32_t ne,
                                               uint32_t rs, uint32_t re);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t its, uint32_t idx);
uint32_t          HAL_FDCAN_GetState(FDCAN_HandleTypeDef *h);
uint32_t          HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                                const FDCAN_TxHeaderTypeDef *tx, const uint8_t *d);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t loc,
                                         FDCAN_RxHeaderTypeDef *rx, uint8_t *d);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h);

#endif /* __FDCAN_H */
