/**
 * rc_map.c — 遥控摇杆 -> 电机目标
 *
 * 输入：g_rc（remote_control.c，DR16 链路或 rc-tune 插件经 SWD 写）
 * 输出：g_gm6020_* / g_m3508_* 的 run / mode / target
 *
 * 每 1ms：
 *   1) 判断链路是否可用（enabled + link_valid + 未急停 + sequence 还在变）
 *   2) 掉线 -> 解除解锁；在线且摇杆回中 -> 解锁（上电不自启）
 *   3) 模式由滑块 1 决定（0 速度 / 1 角度），每颗电机算出目标转速/角度
 *   4) run=0 时目标清零、模式跟开关
 */
#include "rc_map.h"
#include "remote_control.h"
#include "motors.h"

volatile uint8_t g_rc_map_enable = 1U;
volatile uint8_t g_rc_ok         = 0U;
volatile uint8_t g_rc_armed      = 0U;

/* 每颗电机一份映射状态 */
typedef struct
{
    float   rpm;        /* 斜坡后的转速目标 */
    float   deg;        /* 角度目标 */
} RcMap_t;

static RcMap_t s_m3508;
static RcMap_t s_gm6020;

/* 当前模式（来自滑块 1）：链路正常时跟开关，掉线时保持最后一次 */
static uint8_t s_mode = MOTOR_MODE_SPEED;

/* 链路卡死检测：sequence 不再变化超过 RC_LINK_TIMEOUT_MS 就判掉线 */
static uint8_t  s_seq    = 0U;
static uint16_t s_seq_ms = 0U;

/* ==========================================================================
 * 工具
 * ========================================================================== */

/** 这一拍链路是否还在刷新（sequence 变了就重新计时） */
static uint8_t link_fresh(void)
{
    if (g_rc.sequence != s_seq)
    {
        s_seq    = g_rc.sequence;
        s_seq_ms = 0U;
    }
    else if (s_seq_ms < RC_LINK_TIMEOUT_MS)
    {
        s_seq_ms++;
    }

    return (s_seq_ms < RC_LINK_TIMEOUT_MS) ? 1U : 0U;
}

static int16_t abs_i16(int16_t v)
{
    return (v < 0) ? (int16_t)(-v) : v;
}

/** 一阶斜坡：每拍最多靠近 target 一个 step */
static float slew(float cur, float target, float step)
{
    if (target > (cur + step)) { return cur + step; }
    if (target < (cur - step)) { return cur - step; }
    return target;
}

/** 摇杆上下 -> 目标转速（0 = 停；出死区给 MIN，满偏给 MAX） */
static float axis_to_rpm(int16_t y, int16_t rpm_min, int16_t rpm_max)
{
    float k;

    if (abs_i16(y) <= RC_DEADZONE) { return 0.0f; }

    k = (float)(abs_i16(y) - RC_DEADZONE) / (RC_FULL_SCALE - (float)RC_DEADZONE);
    if (k > 1.0f) { k = 1.0f; }

    k = (float)rpm_min + k * (float)(rpm_max - rpm_min);

    return (y > 0) ? k : -k;
}

/** 摇杆左右 -> 目标角度（度；中位 0，满偏 ±RC_ANGLE_MAX_DEG） */
static float axis_to_deg(int16_t x)
{
    float k;

    if (abs_i16(x) <= RC_DEADZONE) { return 0.0f; }

    k = (float)(abs_i16(x) - RC_DEADZONE) / (RC_FULL_SCALE - (float)RC_DEADZONE);
    if (k > 1.0f) { k = 1.0f; }

    k = k * RC_ANGLE_MAX_DEG;

    return (x > 0) ? k : -k;
}

/* ==========================================================================
 * 单颗电机：轴 -> 模式 / 目标
 * ========================================================================== */
static void update_one(RcMap_t *m, uint8_t mode,
                       int16_t x, int16_t y,
                       int16_t rpm_min, int16_t rpm_max,
                       int8_t speed_sign, int8_t angle_sign,
                       volatile int16_t *out_rpm,
                       volatile float   *out_deg,
                       volatile uint8_t *out_mode)
{
    /* 上下 -> 速度目标（角度模式下也在跟，切回速度时不用重新爬） */
    m->rpm = slew(m->rpm,
                  axis_to_rpm(y, rpm_min, rpm_max) * (float)speed_sign,
                  RC_RPM_SLEW * MOTOR_CTRL_DT_S);

    /* 左右 -> 角度目标 */
#if (RC_ANGLE_CENTER_HOLD != 0)
    if (abs_i16(x) > RC_DEADZONE)
    {
        m->deg = axis_to_deg(x) * (float)angle_sign;
    }
#else
    m->deg = axis_to_deg(x) * (float)angle_sign;
#endif

    *out_rpm  = (int16_t)m->rpm;
    *out_deg  = m->deg;
    *out_mode = mode;
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

void RcMap_Init(void)
{
    s_m3508.rpm  = 0.0f;
    s_m3508.deg  = 0.0f;

    s_gm6020.rpm  = 0.0f;
    s_gm6020.deg  = 0.0f;

    s_mode    = MOTOR_MODE_SPEED;
    g_rc_ok    = 0U;
    g_rc_armed = 0U;

    s_seq    = 0U;
    s_seq_ms = 0U;

    g_m3508_run        = 0U;
    g_m3508_mode       = MOTOR_MODE_SPEED;
    g_m3508_target_rpm = 0;
    g_m3508_target_deg = 0.0f;

    g_gm6020_run        = 0U;
    g_gm6020_mode       = MOTOR_MODE_SPEED;
    g_gm6020_target_rpm = 0;
    g_gm6020_target_deg = 0.0f;
}

void RcMap_Task1ms(void)
{
    int16_t lx = g_rc.axes[0];      /* 左摇杆 左右 */
    int16_t ly = g_rc.axes[1];      /* 左摇杆 上下 */
    int16_t rx = g_rc.axes[2];      /* 右摇杆 左右 */
    int16_t ry = g_rc.axes[3];      /* 右摇杆 上下 */

    uint8_t fresh = link_fresh();
    uint8_t link  = ((g_rc.enabled    != 0U) &&
                     (g_rc.link_valid != 0U) &&
                     (g_rc.stopped    == 0U) &&
                     (fresh          != 0U)) ? 1U : 0U;

    g_rc_ok = link;

    /* 模式开关：滑块 1（面板"1 路输出"）0 = 速度，非 0 = 角度。
     * 链路正常时跟开关；掉线时保持最后一次，避免模式乱跳。 */
    if (link != 0U)
    {
        s_mode = (g_rc.sliders[RC_MODE_SLIDER] != 0U) ? MOTOR_MODE_ANGLE
                                                      : MOTOR_MODE_SPEED;
    }

    /* 解锁条件：链路可用 + 两个摇杆都在中位（上电不自启） */
    if (link == 0U)
    {
        g_rc_armed = 0U;
    }
    else if ((g_rc_armed == 0U) &&
             (abs_i16(lx) <= RC_DEADZONE) && (abs_i16(ly) <= RC_DEADZONE) &&
             (abs_i16(rx) <= RC_DEADZONE) && (abs_i16(ry) <= RC_DEADZONE))
    {
        g_rc_armed = 1U;
    }

    /* 调试模式：不碰 g_*，可以在 Live Watch 里手改目标 */
    if (g_rc_map_enable == 0U) { return; }

    if (g_rc_armed == 0U)
    {
        /* 未解锁/掉线：目标清零、电机停 */
        s_m3508.rpm = 0.0f;
        s_m3508.deg = 0.0f;
        s_gm6020.rpm = 0.0f;
        s_gm6020.deg = 0.0f;

        g_m3508_run        = 0U;
        g_m3508_target_rpm = 0;
        g_m3508_target_deg = 0.0f;
        g_m3508_mode       = s_mode;

        g_gm6020_run        = 0U;
        g_gm6020_target_rpm = 0;
        g_gm6020_target_deg = 0.0f;
        g_gm6020_mode       = s_mode;
        return;
    }

    g_m3508_run  = 1U;
    g_gm6020_run = 1U;

    /* 左摇杆 -> M3508 */
    update_one(&s_m3508, s_mode, lx, ly,
               M3508_RPM_MIN, M3508_RPM_MAX,
               M3508_SPEED_SIGN, M3508_ANGLE_SIGN,
               &g_m3508_target_rpm, &g_m3508_target_deg, &g_m3508_mode);

    /* 右摇杆 -> GM6020 */
    update_one(&s_gm6020, s_mode, rx, ry,
               GM6020_RPM_MIN, GM6020_RPM_MAX,
               GM6020_SPEED_SIGN, GM6020_ANGLE_SIGN,
               &g_gm6020_target_rpm, &g_gm6020_target_deg, &g_gm6020_mode);
}
