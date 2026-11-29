/**
 * sim_main.c — PC 端回归（不用板子、不用电机）
 *
 * 跑的是固件里**同一套** motor.c / motors.c / pid.c / rc_map.c，
 * 只把 FDCAN 和遥控输入换成桩：
 *   - 遥控：直接写 g_rc（和 rc-tune 插件经 SWD 写入等价）
 *   - 电机：一阶惯性模型（稳态转速 = 输出 / 增益，50ms 时间常数）
 *
 * 覆盖：上电不自启 / 解锁条件 / 3508 速度-角度 / 6020 速度-角度 /
 *       摇杆回中 / 掉线 / 反馈超时 / 遥控帧解析。
 *
 * 退出码 0 = 全部通过。
 */
#include <stdio.h>
#include <string.h>

#include "motors.h"
#include "rc_map.h"
#include "remote_control.h"
#include "fdcan.h"

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

/* ==========================================================================
 * 断言
 * ========================================================================== */
static int g_fail = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        if (!(cond)) {                                                      \
            printf("  FAIL: %s (line %d)\n", #cond, __LINE__);              \
            g_fail++;                                                       \
        }                                                                   \
    } while (0)

#define CHECK_NEAR(value, target, tol)                                      \
    do {                                                                    \
        float _v = (float)(value);                                          \
        float _t = (float)(target);                                         \
        if (!((_v >= (_t - (tol))) && (_v <= (_t + (tol))))) {              \
            printf("  FAIL: %s = %.2f，期望 %.2f ± %.2f (line %d)\n",       \
                   #value, _v, _t, (float)(tol), __LINE__);                 \
            g_fail++;                                                       \
        }                                                                   \
    } while (0)

/* ==========================================================================
 * FDCAN 桩
 * ========================================================================== */
static FDCAN_TypeDef s_regs;
FDCAN_HandleTypeDef hfdcan1 = { &s_regs, HAL_FDCAN_STATE_BUSY };

#define RXQ_SIZE 8
static struct { uint32_t id; uint8_t d[8]; } s_rxq[RXQ_SIZE];
static int s_rx_head = 0;
static int s_rx_tail = 0;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f)
{
    (void)h; (void)f;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t ns, uint32_t ne,
                                               uint32_t rs, uint32_t re)
{
    (void)h; (void)ns; (void)ne; (void)rs; (void)re;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t its, uint32_t idx)
{
    (void)h; (void)its; (void)idx;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetState(FDCAN_HandleTypeDef *h)            { return h->State; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h)  { (void)h; return 3U; }

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                                const FDCAN_TxHeaderTypeDef *tx, const uint8_t *d)
{
    (void)h; (void)tx; (void)d;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t loc,
                                         FDCAN_RxHeaderTypeDef *rx, uint8_t *d)
{
    (void)h; (void)loc;

    if (s_rx_tail == s_rx_head) { return 1; }

    rx->Identifier = s_rxq[s_rx_tail].id;
    rx->IdType     = FDCAN_STANDARD_ID;
    memcpy(d, s_rxq[s_rx_tail].d, 8);

    s_rx_tail = (s_rx_tail + 1) % RXQ_SIZE;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)  { (void)h; return HAL_OK; }

/* ==========================================================================
 * 电机模型
 * ========================================================================== */
typedef struct
{
    float rpm;
    float angle;    /* 编码器计数（多圈，float） */
    float gain;     /* 稳态 rpm = 输出 / gain */
} Plant_t;

static Plant_t s_p6020 = { 0.0f, 0.0f, 75.0f };
static Plant_t s_p3508 = { 0.0f, 0.0f, 4.0f };

static int s_feed = 1;      /* 0 = 停发反馈（测掉线） */
static int s_stream = 1;    /* 0 = sequence 不再变化（测链路卡死） */

static void plant_step(Plant_t *p, int16_t cmd)
{
    float target = (float)cmd / p->gain;

    p->rpm   += (target - p->rpm) * 0.02f;                         /* 50ms 一阶惯性 */
    p->angle += p->rpm * (8192.0f / 60.0f) * MOTOR_CTRL_DT_S;      /* 转速 -> 计数 */
}

static void rx_push(uint32_t id, const uint8_t *d)
{
    int next = (s_rx_head + 1) % RXQ_SIZE;

    if (next == s_rx_tail) { return; }

    s_rxq[s_rx_head].id = id;
    memcpy(s_rxq[s_rx_head].d, d, 8);
    s_rx_head = next;
}

static void feedback(uint32_t id, float angle, float rpm)
{
    uint8_t  d[8] = {0};
    int32_t  a    = (int32_t)angle % MOTOR_COUNTS_PER_REV;
    uint16_t ru   = (uint16_t)(int16_t)rpm;

    if (a < 0) { a += MOTOR_COUNTS_PER_REV; }

    d[0] = (uint8_t)((a >> 8) & 0xFF);
    d[1] = (uint8_t)(a & 0xFF);
    d[2] = (uint8_t)(ru >> 8);
    d[3] = (uint8_t)(ru & 0xFF);
    d[6] = 40U;

    rx_push(id, d);
}

static void feed_back(void)
{
    feedback(0x205U, s_p6020.angle, s_p6020.rpm);
    feedback(0x201U, s_p3508.angle, s_p3508.rpm);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}

/* 跑 n 个 1ms 周期 */
static void step(int n)
{
    int i;

    for (i = 0; i < n; i++)
    {
        /* rc-tune 使能后每 20ms 发一帧；这里按 1ms 模拟，sequence 一直在变 */
        if ((s_stream != 0) && (g_rc.link_valid != 0U)) { g_rc.sequence++; }

        RcMap_Task1ms();
        Motors_Task1ms();

        plant_step(&s_p6020, g_gm6020_cmd);
        plant_step(&s_p3508, g_m3508_cmd);

        if (s_feed != 0) { feed_back(); }
    }
}

/* ==========================================================================
 * 遥控输入桩：直接写 g_rc（等价于 rc-tune 经 SWD 写）
 * ========================================================================== */
static void rc_set(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                   uint8_t enabled, uint8_t stopped)
{
    g_rc.axes[0]  = lx;
    g_rc.axes[1]  = ly;
    g_rc.axes[2]  = rx;
    g_rc.axes[3]  = ry;
    g_rc.enabled  = enabled;
    g_rc.stopped  = stopped;
    g_rc.link_valid = (enabled != 0U) ? 1U : 0U;
}

/** 模式开关（滑块 1）：0 = 速度，1 = 角度 */
static void rc_mode(uint8_t angle)
{
    g_rc.sliders[0] = (angle != 0U) ? 1U : 0U;
}

/** 回中、断链、把电机停下来 */
static void rest(void)
{
    g_rc.sliders[0] = 0U;
    rc_set(0, 0, 0, 0, 0, 0);
    step(300);
}

/* ==========================================================================
 * 遥控帧解析（验证 UART 链路和 g_rc 布局）
 * ========================================================================== */
static uint16_t crc16(const uint8_t *p)
{
    uint16_t crc = 0xFFFFU;
    unsigned i, bit;

    for (i = 2U; i < 18U; i++)
    {
        crc ^= (uint16_t)p[i] << 8;

        for (bit = 0U; bit < 8U; bit++)
        {
            uint16_t next = (uint16_t)(crc << 1);

            crc = (uint16_t)(((crc & 0x8000U) != 0U) ? (uint16_t)(next ^ 0x1021U) : next);
        }
    }

    return crc;
}

static void rc_frame(int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                     uint16_t slider0, uint8_t enabled)
{
    static uint8_t seq = 1;
    uint8_t  f[20] = {0};
    uint16_t crc;
    unsigned i;

    f[0] = 0xA5U;
    f[1] = 0x5AU;
    f[2] = 1U;              /* 协议版本 1：轴 int16 LE，滑块 2 路 16 位 */
    f[3] = seq++;

    for (i = 0U; i < 4U; i++)
    {
        int16_t v = 0;
        if (i == 0U) { v = lx; }
        if (i == 1U) { v = ly; }
        if (i == 2U) { v = rx; }
        if (i == 3U) { v = ry; }
        f[4U + 2U * i] = (uint8_t)((uint16_t)v & 0xFFU);
        f[5U + 2U * i] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
    }

    f[12] = (uint8_t)(slider0 & 0xFFU);         /* 滑块 1（模式开关） */
    f[13] = (uint8_t)((slider0 >> 8) & 0xFFU);

    f[16] = enabled ? 0x01U : 0x02U;    /* bit0 使能，bit1 急停 */
    f[17] = 0U;

    crc = crc16(f);
    f[18] = (uint8_t)(crc & 0xFFU);
    f[19] = (uint8_t)(crc >> 8);

    for (i = 0U; i < 20U; i++) { RC_ProcessByte(f[i]); }
}

/* ==========================================================================
 * 场景
 * ========================================================================== */

static void test_powerup(void)
{
    printf("[1] 上电不自启\n");
    rest();

    CHECK(g_gm6020_run == 0U);
    CHECK(g_m3508_run == 0U);
    CHECK(g_gm6020_cmd == 0);
    CHECK(g_m3508_cmd == 0);
    CHECK(g_gm6020_state == 0U);
    CHECK(g_m3508_state == 0U);
    CHECK(g_m3508_mode == MOTOR_MODE_SPEED);    /* 开关默认 0 = 速度 */
}

static void test_arm(void)
{
    printf("[2] 解锁：使能 + 摇杆回中\n");

    /* 摇杆没回中：不许解锁 */
    rc_set(0, 600, 0, 0, 1, 0);
    step(5);
    CHECK(g_rc_armed == 0U);
    CHECK(g_m3508_run == 0U);

    /* 回中后解锁 */
    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_rc_armed == 1U);
    CHECK(g_m3508_run == 1U);
    CHECK(g_gm6020_run == 1U);
    CHECK(g_m3508_target_rpm == 0);
    CHECK_NEAR(g_m3508_target_deg, 0.0f, 0.01f);
}

static void test_m3508_speed(void)
{
    printf("[3] 左摇杆上下 -> 3508 速度\n");

    /* 上 50%：500 + (500-60)/(1000-60)*(1500-500) ≈ 968 */
    rc_set(0, 500, 0, 0, 1, 0);
    step(1500);

    CHECK(g_m3508_mode == MOTOR_MODE_SPEED);
    CHECK_NEAR(g_m3508_target_rpm, 968.0f, 3.0f);
    CHECK(g_m3508_cmd > 0);
    CHECK_NEAR(g_m3508_rpm, 968.0f, 120.0f);

    /* 下 50%：反转 */
    rc_set(0, -500, 0, 0, 1, 0);
    step(2000);

    CHECK_NEAR(g_m3508_target_rpm, -968.0f, 3.0f);
    CHECK(g_m3508_cmd < 0);
    CHECK_NEAR(g_m3508_rpm, -968.0f, 120.0f);

    /* 满偏：1500 */
    rc_set(0, 1000, 0, 0, 1, 0);
    step(1500);
    CHECK_NEAR(g_m3508_target_rpm, 1500.0f, 3.0f);

    /* 回中：停 */
    rc_set(0, 0, 0, 0, 1, 0);
    step(1500);
    CHECK(g_m3508_target_rpm == 0);
    CHECK_NEAR(g_m3508_rpm, 0.0f, 30.0f);

    /* 速度模式下左右轴不切模式（模式只认滑块 1） */
    rc_set(800, 0, 0, 0, 1, 0);
    step(300);
    CHECK(g_m3508_mode == MOTOR_MODE_SPEED);
    CHECK(g_m3508_target_rpm == 0);

    rc_set(0, 0, 0, 0, 1, 0);
    step(300);
}

static void test_m3508_angle(void)
{
    printf("[4] 滑块=1 + 左摇杆左右 -> 3508 角度\n");

    rc_mode(1);

    /* 左 50%：-((500-60)/940)*360 ≈ -168.5° */
    rc_set(-500, 0, 0, 0, 1, 0);
    step(5000);

    CHECK(g_m3508_mode == MOTOR_MODE_ANGLE);
    CHECK_NEAR(g_m3508_target_deg, -168.5f, 2.0f);
    CHECK_NEAR(g_m3508_angle_deg, -168.5f, 8.0f);

    /* 角度模式下上下轴不切模式 */
    rc_set(-500, 800, 0, 0, 1, 0);
    step(500);
    CHECK(g_m3508_mode == MOTOR_MODE_ANGLE);
    CHECK_NEAR(g_m3508_target_deg, -168.5f, 2.0f);

    /* 右 25%：+(250-60)/940*360 ≈ +72.8° */
    rc_set(250, 0, 0, 0, 1, 0);
    step(4000);
    CHECK_NEAR(g_m3508_target_deg, 72.8f, 2.0f);
    CHECK_NEAR(g_m3508_angle_deg, 72.8f, 8.0f);

    /* 回中：目标回 0°，角度模式不变 */
    rc_set(0, 0, 0, 0, 1, 0);
    step(5000);
    CHECK(g_m3508_mode == MOTOR_MODE_ANGLE);
    CHECK_NEAR(g_m3508_target_deg, 0.0f, 0.5f);
    CHECK_NEAR(g_m3508_angle_deg, 0.0f, 8.0f);

    rc_mode(0);
}

static void test_gm6020(void)
{
    printf("[5] 右摇杆 -> 6020 速度 / 角度\n");

    rc_mode(0);

    /* 上 30%：60 + (300-60)/940*(320-60) ≈ 126.4 rpm */
    rc_set(0, 0, 0, 300, 1, 0);
    step(1500);

    CHECK(g_gm6020_mode == MOTOR_MODE_SPEED);
    CHECK_NEAR(g_gm6020_target_rpm, 126.4f, 3.0f);
    CHECK(g_gm6020_cmd > 0);
    CHECK_NEAR(g_gm6020_rpm, 126.4f, 20.0f);

    /* 反转 */
    rc_set(0, 0, 0, -300, 1, 0);
    step(2000);
    CHECK_NEAR(g_gm6020_target_rpm, -126.4f, 3.0f);
    CHECK_NEAR(g_gm6020_rpm, -126.4f, 20.0f);

    /* 切角度模式：右满偏 = +360° */
    rc_mode(1);
    rc_set(0, 0, 1000, 0, 1, 0);
    step(6000);

    CHECK(g_gm6020_mode == MOTOR_MODE_ANGLE);
    CHECK_NEAR(g_gm6020_target_deg, 360.0f, 1.0f);
    CHECK_NEAR(g_gm6020_angle_deg, 360.0f, 10.0f);

    /* 左满偏：角度 -360° */
    rc_set(0, 0, -1000, 0, 1, 0);
    step(8000);
    CHECK_NEAR(g_gm6020_target_deg, -360.0f, 1.0f);
    CHECK_NEAR(g_gm6020_angle_deg, -360.0f, 12.0f);

    rc_mode(0);
}

static void test_sweep(void)
{
    float max_err = 0.0f;
    int16_t i;

    printf("[6] 角度连续扫动（模拟鼠标拖动）\n");

    rc_mode(1);

    /* 先停在 -360° */
    rc_set(-1000, 0, 0, 0, 1, 0);
    step(4000);

    /* 2 秒从 -360° 扫到 +360°（每 20ms 动一格，模拟面板 50Hz） */
    for (i = -1000; i <= 1000; i = (int16_t)(i + 10))
    {
        float e;

        rc_set(i, 0, 0, 0, 1, 0);
        step(20);

        CHECK(g_m3508_mode == MOTOR_MODE_ANGLE);

        e = g_m3508_angle_error;
        if (e < 0.0f) { e = -e; }
        if (e > max_err) { max_err = e; }
    }

    step(3000);

    printf("     扫动过程中最大角度误差 %.1f°\n", max_err);
    CHECK(max_err < 90.0f);
    CHECK_NEAR(g_m3508_angle_deg, 360.0f, 15.0f);

    rc_mode(0);
}

static void test_speed_then_angle(void)
{
    printf("[7] 速度转很久后切角度：不会把圈数倒回来\n");

    rc_mode(0);

    /* 速度模式 1500 rpm 转 5 秒（约 125 圈） */
    rc_set(0, 1000, 0, 0, 1, 0);
    step(5000);

    CHECK(g_m3508_mode == MOTOR_MODE_SPEED);
    CHECK_NEAR(g_m3508_rpm, 1500.0f, 60.0f);

    /* 拨到角度模式：当前位置应成为新 0°，只走 -168.5°，而不是倒 125 圈 */
    rc_mode(1);
    rc_set(-500, 0, 0, 0, 1, 0);
    step(5000);

    CHECK(g_m3508_mode == MOTOR_MODE_ANGLE);
    CHECK_NEAR(g_m3508_target_deg, -168.5f, 2.0f);
    CHECK_NEAR(g_m3508_angle_deg, -168.5f, 8.0f);

    rc_mode(0);
}

static void test_failsafe(void)
{
    printf("[8] 断链 / 急停\n");

    rc_mode(0);

    rc_set(0, 500, 0, 0, 1, 0);
    step(1000);
    CHECK(g_m3508_run == 1U);

    /* 面板断流：看门狗写 enabled=0 / stopped=1 */
    rc_set(0, 500, 0, 0, 0, 1);
    step(3);
    CHECK(g_rc_ok == 0U);
    CHECK(g_rc_armed == 0U);
    CHECK(g_m3508_run == 0U);
    CHECK(g_m3508_cmd == 0);

    /* 恢复后要重新回中才解锁 */
    rc_set(0, 500, 0, 0, 1, 0);
    step(3);
    CHECK(g_rc_armed == 0U);
    CHECK(g_m3508_run == 0U);

    rc_set(0, 0, 0, 0, 1, 0);
    step(3);
    CHECK(g_rc_armed == 1U);
    CHECK(g_m3508_run == 1U);
}

static void test_feedback_timeout(void)
{
    printf("[9] 反馈超时 -> 输出 0\n");

    rc_mode(0);

    rc_set(0, 500, 0, 0, 1, 0);
    step(800);
    CHECK(g_m3508_online == 1U);
    CHECK(g_m3508_cmd != 0);

    s_feed = 0;
    step(150);              /* > 100ms 没有反馈 */

    CHECK(g_m3508_online == 0U);
    CHECK(g_m3508_cmd == 0);
    CHECK(g_m3508_state == 0U);

    s_feed = 1;
    step(20);
    CHECK(g_m3508_online == 1U);
}

static void test_rc_frame(void)
{
    printf("[11] 遥控帧解析（UART 链路）\n");

    RC_Reset();
    rc_frame(100, -200, 300, -400, 1, 1);

    CHECK(g_rc.axes[0] == 100);
    CHECK(g_rc.axes[1] == -200);
    CHECK(g_rc.axes[2] == 300);
    CHECK(g_rc.axes[3] == -400);
    CHECK(g_rc.sliders[0] == 1U);       /* 模式开关 = 1（角度） */
    CHECK(g_rc.enabled == 1U);
    CHECK(g_rc.link_valid == 1U);
    CHECK(g_rc.valid_frames == 1U);
}

static void test_stale_link(void)
{
    printf("[10] 链路卡死：sequence 不再变化\n");

    rc_set(0, 0, 0, 0, 1, 0);
    step(5);
    CHECK(g_rc_ok == 1U);
    CHECK(g_m3508_run == 1U);

    s_stream = 0;
    step(600);                  /* > RC_LINK_TIMEOUT_MS */
    CHECK(g_rc_ok == 0U);
    CHECK(g_rc_armed == 0U);
    CHECK(g_m3508_run == 0U);
    CHECK(g_m3508_cmd == 0);

    s_stream = 1;
    step(5);
    CHECK(g_rc_ok == 1U);
    CHECK(g_rc_armed == 1U);
}

/* ==========================================================================
 * main
 * ========================================================================== */
int main(void)
{
    Motors_Init();
    RcMap_Init();
    RC_Reset();

    test_powerup();
    test_arm();
    test_m3508_speed();
    test_m3508_angle();
    test_gm6020();
    test_sweep();
    test_speed_then_angle();
    test_failsafe();
    test_feedback_timeout();
    test_stale_link();
    test_rc_frame();

    printf("\n%s：%d 个失败\n", (g_fail == 0) ? "全部通过" : "有失败", g_fail);

    return (g_fail == 0) ? 0 : 1;
}
