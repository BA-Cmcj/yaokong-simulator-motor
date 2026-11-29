/**
 * motors.c — 两颗电机的实例、CAN 收发、g_* 监视变量
 *
 * 1ms 顺序（main.c 每毫秒调一次 Motors_Task1ms）：
 *   GM6020 算一拍 -> 写 0x1FF 槽 0 -> 刷 g_gm6020_*
 *   M3508  算一拍 -> 写 0x200 槽 0 -> 刷 g_m3508_*
 *   每 100ms 查一次 bus-off
 *
 * 收：一个中断按 ID 分发（0x205 -> GM6020，0x201 -> M3508）。
 * 算法全在 motor.c，本文件只管"用哪套参数、发哪个帧、给哪些变量看"。
 */
#include "motors.h"
#include "fdcan.h"          /* hfdcan1 + stm32h7xx_hal.h */

#include <stddef.h>         /* NULL */

/* ==========================================================================
 * CAN 身份（改 ID 时：控制帧的槽位字节 + 反馈帧 ID 要一起改）
 * ========================================================================== */
#define GM6020_TX_ID            0x1FFU
#define GM6020_RX_ID            0x205U
#define M3508_TX_ID             0x200U
#define M3508_RX_ID             0x201U

/** bus-off 检查周期（ms） */
#define BUSOFF_CHECK_MS         100U

/* ==========================================================================
 * 编译期检查（只防参数填错）
 * ========================================================================== */
#if (GM6020_OUT_LIMIT > 30000)
#error "GM6020_OUT_LIMIT 不能超过协议上限 30000"
#endif

#if (M3508_OUT_LIMIT > 16384)
#error "M3508_OUT_LIMIT 不能超过协议上限 16384"
#endif

#if (GM6020_ANGLE_MAX_RPM > GM6020_MAX_RPM)
#error "GM6020_ANGLE_MAX_RPM 不能超过 GM6020_MAX_RPM"
#endif

#if (M3508_ANGLE_MAX_RPM > M3508_MAX_RPM)
#error "M3508_ANGLE_MAX_RPM 不能超过 M3508_MAX_RPM"
#endif

/* ==========================================================================
 * 输入（rc_map.c 每 1ms 写）
 * ========================================================================== */
volatile uint8_t g_gm6020_run        = 0U;
volatile uint8_t g_gm6020_mode       = MOTOR_MODE_SPEED;
volatile int16_t g_gm6020_target_rpm = 0;
volatile float   g_gm6020_target_deg = 0.0f;

volatile uint8_t g_m3508_run        = 0U;
volatile uint8_t g_m3508_mode       = MOTOR_MODE_SPEED;
volatile int16_t g_m3508_target_rpm = 0;
volatile float   g_m3508_target_deg = 0.0f;

/* ==========================================================================
 * 监视（只写不读，volatile 防止被优化掉）
 * ========================================================================== */
volatile int16_t  g_gm6020_rpm          = 0;
volatile int16_t  g_gm6020_rpm_target   = 0;
volatile float    g_gm6020_angle_deg    = 0.0f;
volatile int16_t  g_gm6020_angle_turn   = 0;
volatile float    g_gm6020_angle_error  = 0.0f;
volatile int16_t  g_gm6020_rpm_error    = 0;
volatile int16_t  g_gm6020_cmd          = 0;
volatile int16_t  g_gm6020_current      = 0;
volatile uint8_t  g_gm6020_temp         = 0U;
volatile uint8_t  g_gm6020_online       = 0U;
volatile uint32_t g_gm6020_rx_count     = 0U;
volatile uint8_t  g_gm6020_state        = (uint8_t)MOTOR_STATE_IDLE;
volatile float    g_gm6020_i_speed      = 0.0f;
volatile float    g_gm6020_i_angle      = 0.0f;

volatile int16_t  g_m3508_rpm           = 0;
volatile float    g_m3508_rpm_out       = 0.0f;
volatile int16_t  g_m3508_rpm_target    = 0;
volatile float    g_m3508_angle_deg     = 0.0f;
volatile int16_t  g_m3508_angle_turn    = 0;
volatile float    g_m3508_angle_error   = 0.0f;
volatile int16_t  g_m3508_rpm_error     = 0;
volatile int16_t  g_m3508_cmd           = 0;
volatile int16_t  g_m3508_current       = 0;
volatile uint8_t  g_m3508_temp          = 0U;
volatile uint8_t  g_m3508_online        = 0U;
volatile uint32_t g_m3508_rx_count      = 0U;
volatile uint8_t  g_m3508_state         = (uint8_t)MOTOR_STATE_IDLE;
volatile float    g_m3508_i_speed       = 0.0f;
volatile float    g_m3508_i_angle       = 0.0f;

volatile uint32_t g_can_rx_total   = 0U;
volatile uint32_t g_can_rx_unknown = 0U;
volatile uint32_t g_can_tx_fail    = 0U;
volatile uint32_t g_can_busoff_cnt = 0U;
volatile uint32_t g_can_last_rx_id = 0U;

/* ==========================================================================
 * 两颗电机的参数（数值全部来自 motors.h 的参数区）
 * ========================================================================== */
static const Motor_Config_t s_cfg_gm6020 =
{
    .out_limit         = GM6020_OUT_LIMIT,
    .ff_gain           = GM6020_FF_GAIN,
    .speed_kp          = GM6020_SPEED_KP,
    .speed_ki          = GM6020_SPEED_KI,
    .speed_kd          = GM6020_SPEED_KD,
    .speed_i_band      = GM6020_SPEED_I_BAND,
    .angle_kp          = GM6020_ANGLE_KP,
    .angle_ki          = GM6020_ANGLE_KI,
    .angle_kd          = GM6020_ANGLE_KD,
    .angle_i_band      = GM6020_ANGLE_I_BAND,
    .angle_hold_enable = GM6020_ANGLE_HOLD,
    .angle_max_rpm     = GM6020_ANGLE_MAX_RPM,
    .max_rpm           = GM6020_MAX_RPM,
};

static const Motor_Config_t s_cfg_m3508 =
{
    .out_limit         = M3508_OUT_LIMIT,
    .ff_gain           = M3508_FF_GAIN,
    .speed_kp          = M3508_SPEED_KP,
    .speed_ki          = M3508_SPEED_KI,
    .speed_kd          = M3508_SPEED_KD,
    .speed_i_band      = M3508_SPEED_I_BAND,
    .angle_kp          = M3508_ANGLE_KP,
    .angle_ki          = M3508_ANGLE_KI,
    .angle_kd          = M3508_ANGLE_KD,
    .angle_i_band      = M3508_ANGLE_I_BAND,
    .angle_hold_enable = M3508_ANGLE_HOLD,
    .angle_max_rpm     = M3508_ANGLE_MAX_RPM,
    .max_rpm           = M3508_MAX_RPM,
};

/* ==========================================================================
 * 运行状态
 * ========================================================================== */
static Motor_t  s_gm6020;
static Motor_t  s_m3508;
static uint32_t s_tick = 0U;    /* 只管 bus-off 检查周期 */

/* ==========================================================================
 * 发送：一帧 8 字节 = 4 个槽位，本工程每颗电机占自己帧的槽 0
 * ========================================================================== */
static void CanSend(uint32_t std_id, int16_t value)
{
    uint8_t  data[8] = {0};
    uint16_t raw     = (uint16_t)value;
    FDCAN_TxHeaderTypeDef tx;

    data[0] = (uint8_t)(raw >> 8);
    data[1] = (uint8_t)(raw & 0x00FFU);

    tx.Identifier          = std_id;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0U;

    /* 三道检查：外设没初始化 / 没 Start 或 bus-off / 发送 FIFO 满 */
    if (hfdcan1.Instance == NULL)                             { g_can_tx_fail++; return; }
    if (HAL_FDCAN_GetState(&hfdcan1) != HAL_FDCAN_STATE_BUSY) { g_can_tx_fail++; return; }
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U)         { g_can_tx_fail++; return; }

    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, data) != HAL_OK)
    {
        g_can_tx_fail++;
    }
}

/* ==========================================================================
 * 接收：中断里按 ID 分发
 *  ⚠️ 全工程只有这一个 HAL_FDCAN_RxFifo0Callback 定义
 * ========================================================================== */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) { return; }
    if (hfdcan->Instance != hfdcan1.Instance)               { return; }

    /* 一次可能来了多帧，循环取空 */
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) == HAL_OK)
    {
        g_can_rx_total++;
        g_can_last_rx_id = rx.Identifier;

        if (rx.IdType != FDCAN_STANDARD_ID)      { g_can_rx_unknown++; }
        else if (rx.Identifier == GM6020_RX_ID)  { Motor_OnFeedback(&s_gm6020, data); }
        else if (rx.Identifier == M3508_RX_ID)   { Motor_OnFeedback(&s_m3508, data); }
        else                                     { g_can_rx_unknown++; }
    }
}

/* ==========================================================================
 * bus-off 恢复（拔一次 CAN 线就会进 bus-off）
 * ========================================================================== */
static void CanRecoverBusOff(void)
{
    if (hfdcan1.Instance == NULL)                     { return; }
    if ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) == 0U) { return; }

    (void)HAL_FDCAN_Stop(&hfdcan1);
    (void)HAL_FDCAN_Start(&hfdcan1);
    g_can_busoff_cnt++;
}

/* ==========================================================================
 * 监视变量
 * ========================================================================== */
static void gm6020_watch(void)
{
    g_gm6020_rpm         = Motor_GetRpm(&s_gm6020);
    g_gm6020_rpm_target  = (int16_t)s_gm6020.target_rpm;
    g_gm6020_angle_deg   = s_gm6020.angle_deg;
    g_gm6020_angle_turn  = s_gm6020.angle_turn;
    g_gm6020_angle_error = s_gm6020.angle_deg_error;
    g_gm6020_rpm_error   = s_gm6020.rpm_error;
    g_gm6020_cmd         = s_gm6020.cmd;
    g_gm6020_current     = s_gm6020.current;
    g_gm6020_temp        = s_gm6020.temp;
    g_gm6020_online      = Motor_IsOnline(&s_gm6020) ? 1U : 0U;
    g_gm6020_rx_count    = s_gm6020.rx_count;
    g_gm6020_state       = (uint8_t)s_gm6020.state;
    g_gm6020_i_speed     = s_gm6020.pid_speed.integral;
    g_gm6020_i_angle     = s_gm6020.pid_angle.integral;
}

static void m3508_watch(void)
{
    g_m3508_rpm         = Motor_GetRpm(&s_m3508);
    g_m3508_rpm_out     = (float)g_m3508_rpm / M3508_GEAR_RATIO;
    g_m3508_rpm_target  = (int16_t)s_m3508.target_rpm;
    g_m3508_angle_deg   = s_m3508.angle_deg;
    g_m3508_angle_turn  = s_m3508.angle_turn;
    g_m3508_angle_error = s_m3508.angle_deg_error;
    g_m3508_rpm_error   = s_m3508.rpm_error;
    g_m3508_cmd         = s_m3508.cmd;
    g_m3508_current     = s_m3508.current;
    g_m3508_temp        = s_m3508.temp;
    g_m3508_online      = Motor_IsOnline(&s_m3508) ? 1U : 0U;
    g_m3508_rx_count    = s_m3508.rx_count;
    g_m3508_state       = (uint8_t)s_m3508.state;
    g_m3508_i_speed     = s_m3508.pid_speed.integral;
    g_m3508_i_angle     = s_m3508.pid_angle.integral;
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

void Motors_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};

    /* 1) 滤波器全通过：中断里本来就按 ID 分发，精准筛选要改 CubeMX 生成的文件 */
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

    /* 2) 远程帧丢弃（DJI 只用数据帧） */
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    /* 3) 打开 RxFifo0 新消息中断 */
    (void)HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);

    /* 4) 两颗电机 */
    Motor_Init(&s_gm6020, &s_cfg_gm6020);
    Motor_Init(&s_m3508,  &s_cfg_m3508);

    /* 5) 清总线计数 */
    s_tick           = 0U;
    g_can_rx_total   = 0U;
    g_can_rx_unknown = 0U;
    g_can_tx_fail    = 0U;
    g_can_busoff_cnt = 0U;
    g_can_last_rx_id = 0U;
}

void Motors_Task1ms(void)
{
    Motor_Input_t in;
    int16_t       cmd;

    s_tick++;

    /* ---- GM6020：算一拍 -> 刷新监视 -> 发 0x1FF ---- */
    in.run        = g_gm6020_run;
    in.mode       = g_gm6020_mode;
    in.target_rpm = g_gm6020_target_rpm;
    in.target_deg = g_gm6020_target_deg;

    cmd = Motor_Task1ms(&s_gm6020, &in);
    gm6020_watch();
    CanSend(GM6020_TX_ID, cmd);

    /* ---- M3508：算一拍 -> 刷新监视 -> 发 0x200 ---- */
    in.run        = g_m3508_run;
    in.mode       = g_m3508_mode;
    in.target_rpm = g_m3508_target_rpm;
    in.target_deg = g_m3508_target_deg;

    cmd = Motor_Task1ms(&s_m3508, &in);
    m3508_watch();
    CanSend(M3508_TX_ID, cmd);

    if ((s_tick % BUSOFF_CHECK_MS) == 0U)
    {
        CanRecoverBusOff();
    }
}

void Motors_StopAll(void)
{
    g_gm6020_run = 0U;
    g_m3508_run  = 0U;

    Motor_Reset(&s_gm6020);
    Motor_Reset(&s_m3508);

    /* 主循环不再跑、等不到下一拍，所以立刻各发一帧 0 */
    CanSend(GM6020_TX_ID, 0);
    CanSend(M3508_TX_ID, 0);
}
