/**
 * motor.c — 单颗电机的闭环算法（GM6020 / M3508 共用）
 *
 * 每 1ms 调一次 Motor_Task1ms()：
 *   1) run 0->1 锁存模式、清 PID；1->0 停机、清 PID
 *   2) 掉线（100ms 没反馈）-> 输出 0
 *   3) 速度模式：目标转速 -> 前馈 + 转速 PI -> 输出
 *      角度模式：目标角度 - 实测角度 -> 角度 PI -> 目标转速 -> 转速 PI -> 输出
 *   4) 每拍更新监视量（角度、误差、转速误差），motors.c 搬到 g_* 变量
 */
#include "motor.h"

/* ==========================================================================
 * 小工具
 * ========================================================================== */

static int16_t clamp_rpm(int32_t rpm, int16_t max_rpm)
{
    if (rpm > (int32_t)max_rpm)  { return max_rpm; }
    if (rpm < -(int32_t)max_rpm) { return (int16_t)(-(int32_t)max_rpm); }
    return (int16_t)rpm;
}

static int32_t clamp_out(float u, int16_t limit)
{
    if (u > (float)limit)  { return (int32_t)limit; }
    if (u < -(float)limit) { return -(int32_t)limit; }
    return (int32_t)u;
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

/** 度 -> 编码器计数。NaN 当 0；限幅防 float 转 int32 溢出（正常用不到） */
static int32_t deg_to_counts(float deg)
{
    float c;

    if (deg != deg) { return 0; }

    c = deg * MOTOR_COUNTS_PER_DEG;

    if (c >  2.0e9f) { c =  2.0e9f; }
    if (c < -2.0e9f) { c = -2.0e9f; }

    return (int32_t)c;
}

/** 任意多圈计数 -> 单圈角度（度，0~360，四舍五入） */
static int16_t turn_deg(int32_t counts)
{
    int32_t a = counts % (int32_t)MOTOR_COUNTS_PER_REV;

    if (a < 0) { a += (int32_t)MOTOR_COUNTS_PER_REV; }

    return (int16_t)((a * 360 + (int32_t)MOTOR_COUNTS_HALF_REV) / (int32_t)MOTOR_COUNTS_PER_REV);
}

static void hold_reset(Motor_t *m)
{
    m->hold_active = false;
    m->hold_ms     = 0U;
}

/* ==========================================================================
 * 1. 启停锁存：run 0 -> 1 / 1 -> 0 只在跳变那一拍做事
 * ========================================================================== */

static void latch_run(Motor_t *m, const Motor_Input_t *in)
{
    if (in->run != 0U)
    {
        if (m->running) { return; }

        m->running    = true;
        m->mode       = (in->mode != 0U) ? MOTOR_MODE_ANGLE : MOTOR_MODE_SPEED;
        m->state      = (m->mode == MOTOR_MODE_ANGLE) ? MOTOR_STATE_ANGLE : MOTOR_STATE_SPEED;
        m->target_rpm = 0.0f;
        m->cmd        = 0;

        m->last_angle_err     = 0.0f;
        m->last_target_rpm    = 0;
        m->last_target_counts = deg_to_counts(in->target_deg);

        /* 解锁：把当前位置当角度基准，避免带着上次运行的旧零点起步 */
        m->angle_zero_req = true;

        PID_Reset(&m->pid_speed);
        PID_Reset(&m->pid_angle);
        hold_reset(m);
    }
    else if (m->running)
    {
        m->running    = false;
        m->state      = MOTOR_STATE_IDLE;
        m->target_rpm = 0.0f;
        m->cmd        = 0;

        PID_Reset(&m->pid_speed);
        PID_Reset(&m->pid_angle);
        hold_reset(m);
    }
}

/* ==========================================================================
 * 2. 模式切换：速度 <-> 角度，切的那一拍清 PID（上一模式的积分不能带过来）
 * ========================================================================== */

static void update_mode(Motor_t *m, const Motor_Input_t *in)
{
    uint8_t mode = (in->mode != 0U) ? MOTOR_MODE_ANGLE : MOTOR_MODE_SPEED;

    if (mode == m->mode) { return; }

    m->mode               = mode;
    m->target_rpm         = 0.0f;
    m->last_angle_err     = 0.0f;
    m->last_target_rpm    = 0;
    m->last_target_counts = deg_to_counts(in->target_deg);

    /* 切到角度模式：速度模式可能已经转了很多圈，把当前位置清成 0°，
     * 否则目标 0° 会让电机把转过的圈全部倒回来（要转好几秒）。 */
    if (mode == MOTOR_MODE_ANGLE)
    {
        m->angle_zero_req = true;
    }

    PID_Reset(&m->pid_speed);
    PID_Reset(&m->pid_angle);
    hold_reset(m);

    if (m->running)
    {
        m->state = (mode == MOTOR_MODE_ANGLE) ? MOTOR_STATE_ANGLE : MOTOR_STATE_SPEED;
    }
}

/* ==========================================================================
 * 3. 转速环：目标 rpm -> 输出（前馈 + PI）
 * ========================================================================== */

static int32_t speed_control(Motor_t *m, float target_rpm)
{
    float err = target_rpm - (float)m->rpm;
    float ff;
    float fb;

    /* 目标下调/换向：误差已经反号，积分却还在往原方向推 —— 清掉积分，
     * 让 P 立刻刹车；否则会带着旧偏置冲过头，再慢慢爬回来。 */
    if ((absf(err) > MOTOR_SPEED_I_CLEAR_RPM) &&
        ((err * m->pid_speed.integral) < 0.0f))
    {
        PID_Reset(&m->pid_speed);
    }

    ff = target_rpm * m->cfg->ff_gain;
    fb = PID_Calc(&m->pid_speed, err, (float)m->rpm, MOTOR_CTRL_DT_S);

    return clamp_out(ff + fb, m->cfg->out_limit);
}

/* ==========================================================================
 * 4. 角度环：目标角度（计数）-> 目标 rpm -> 转速环
 * ========================================================================== */

static int32_t angle_control(Motor_t *m, int32_t target_counts)
{
    float   err = (float)target_counts - (float)m->angle_abs;
    float   speed_cmd;
    int32_t out;

    /* 目标变了：
     *   - 小步变化（摇杆连续给）只解锁保持锁，不动积分；
     *   - 阶跃式大改目标才清两个积分，当"重新定位"处理。
     * 越过目标（误差变号）：只清转速环积分——角度环积分负责消摩擦静差，保留。 */
    if (target_counts != m->last_target_counts)
    {
        int32_t delta = target_counts - m->last_target_counts;

        if (delta < 0) { delta = -delta; }

        if (delta > MOTOR_ANGLE_RETARGET_COUNTS)
        {
            PID_Reset(&m->pid_angle);
            PID_Reset(&m->pid_speed);
        }

        m->last_target_counts = target_counts;
        hold_reset(m);
    }
    else if ((err * m->last_angle_err) < 0.0f)
    {
        PID_Reset(&m->pid_speed);
    }

    if (err != 0.0f) { m->last_angle_err = err; }

    /* 保持锁：锁着就直接输出常数，不进 PID */
    if ((m->cfg->angle_hold_enable != 0U) && m->hold_active)
    {
        if (absf(err) > MOTOR_HOLD_RELEASE_COUNTS)
        {
            m->hold_active = false;
            m->hold_ms     = 0U;
            PID_Reset(&m->pid_angle);
            PID_Reset(&m->pid_speed);
        }
        else
        {
            m->target_rpm      = 0.0f;
            m->angle_deg_error = err * MOTOR_DEG_PER_COUNT;
            return clamp_out(m->hold_out, m->cfg->out_limit);
        }
    }

    speed_cmd     = PID_Calc(&m->pid_angle, err, (float)m->angle_abs, MOTOR_CTRL_DT_S);
    m->target_rpm = speed_cmd;
    out           = speed_control(m, speed_cmd);

    /* 锁的判定：误差/转速都进静止窗口并持续 300ms，就把输出锁成这段的慢速平均 */
    if (m->cfg->angle_hold_enable != 0U)
    {
        if ((m->rpm <= MOTOR_HOLD_SETTLE_RPM) && (m->rpm >= -MOTOR_HOLD_SETTLE_RPM) &&
            (absf(err) <= MOTOR_HOLD_SETTLE_COUNTS))
        {
            m->hold_lpf += ((float)out - m->hold_lpf) * (1.0f / (float)(1UL << MOTOR_HOLD_LPF_SHIFT));

            if (m->hold_ms < MOTOR_HOLD_SETTLE_MS)
            {
                m->hold_ms++;
            }
            else
            {
                m->hold_out    = m->hold_lpf;
                m->hold_active = true;
                m->hold_ms     = 0U;
            }
        }
        else
        {
            m->hold_ms  = 0U;
            m->hold_lpf = (float)out;
        }
    }

    m->angle_deg_error = err * MOTOR_DEG_PER_COUNT;
    return out;
}

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

void Motor_Init(Motor_t *m, const Motor_Config_t *cfg)
{
    m->cfg = cfg;

    PID_Init(&m->pid_speed, cfg->speed_kp, cfg->speed_ki, cfg->speed_kd,
             (float)cfg->out_limit, cfg->speed_i_band);
    PID_Init(&m->pid_angle, cfg->angle_kp, cfg->angle_ki, cfg->angle_kd,
             (float)cfg->angle_max_rpm, cfg->angle_i_band);

    m->running            = false;
    m->mode               = MOTOR_MODE_SPEED;
    m->state              = MOTOR_STATE_IDLE;
    m->target_rpm         = 0.0f;
    m->cmd                = 0;
    m->last_angle_err     = 0.0f;
    m->last_target_counts = 0;
    m->last_target_rpm    = 0;

    m->hold_active = false;
    m->hold_ms     = 0U;
    m->hold_lpf    = 0.0f;
    m->hold_out    = 0.0f;

    m->angle_deg       = 0.0f;
    m->angle_turn      = 0;
    m->angle_deg_error = 0.0f;
    m->rpm_error       = 0;

    m->tick            = 0U;
    m->rx_count        = 0U;
    m->rx_tick         = 0U;
    m->angle           = 0U;
    m->angle_abs       = 0;
    m->angle_abs_valid = false;
    m->angle_zero_req  = false;
    m->rpm             = 0;
    m->current        = 0;
    m->temp           = 0U;
}

int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in)
{
    m->tick++;

    latch_run(m, in);
    update_mode(m, in);

    m->angle_deg  = (float)m->angle_abs * MOTOR_DEG_PER_COUNT;
    m->angle_turn = turn_deg(m->angle_abs);

    if ((!m->running) || (!Motor_IsOnline(m)))
    {
        /* 停机 / 掉线：不输出，清 PID（掉线恢复后从干净状态起步） */
        m->target_rpm      = 0.0f;
        m->cmd             = 0;
        m->angle_deg_error = 0.0f;
        m->state           = MOTOR_STATE_IDLE;

        PID_Reset(&m->pid_speed);
        PID_Reset(&m->pid_angle);
        hold_reset(m);
    }
    else if (m->mode == MOTOR_MODE_ANGLE)
    {
        if (m->angle_zero_req)
        {
            /* 基准清零要等下一帧反馈在中断里做；这一拍先不控，
             * 避免拿"转了很多圈"的旧误差打一拍。 */
            m->target_rpm         = 0.0f;
            m->cmd                = 0;
            m->angle_deg_error    = 0.0f;
            m->state              = MOTOR_STATE_ANGLE;
            m->last_angle_err     = 0.0f;
            m->last_target_counts = deg_to_counts(in->target_deg);

            PID_Reset(&m->pid_speed);
            PID_Reset(&m->pid_angle);
            hold_reset(m);
        }
        else
        {
            m->cmd   = (int16_t)angle_control(m, deg_to_counts(in->target_deg));
            m->state = m->hold_active ? MOTOR_STATE_HOLD : MOTOR_STATE_ANGLE;
        }
    }
    else
    {
        int16_t target = clamp_rpm((int32_t)in->target_rpm, m->cfg->max_rpm);

        /* 换向（目标过零）：清转速环积分，别让旧积分顶着往反方向冲 */
        if (((target > 0) && (m->last_target_rpm < 0)) ||
            ((target < 0) && (m->last_target_rpm > 0)))
        {
            PID_Reset(&m->pid_speed);
        }

        m->last_target_rpm = target;
        m->target_rpm      = (float)target;
        m->cmd             = (int16_t)speed_control(m, m->target_rpm);
        m->state           = MOTOR_STATE_SPEED;
        m->angle_deg_error = 0.0f;
    }

    m->rpm_error = (int16_t)(m->target_rpm - (float)Motor_GetRpm(m));

    return m->cmd;
}

void Motor_Reset(Motor_t *m)
{
    m->running         = false;
    m->state           = MOTOR_STATE_IDLE;
    m->target_rpm      = 0.0f;
    m->cmd             = 0;
    m->angle_zero_req  = false;

    PID_Reset(&m->pid_speed);
    PID_Reset(&m->pid_angle);
    hold_reset(m);
}

void Motor_OnFeedback(Motor_t *m, const uint8_t *data)
{
    uint16_t raw = (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);

    /* 多圈累计：单圈编码器只能看到 0~8191，靠相邻两帧的差值数圈。
     * 第一帧、或请求清基准时，这一帧的位置就是 0°（之后每帧加 ±4096 内的差值）。 */
    if (m->angle_zero_req)
    {
        m->angle_zero_req  = false;
        m->angle_abs       = 0;
        m->angle_abs_valid = true;
    }
    else if (!m->angle_abs_valid)
    {
        m->angle_abs       = 0;
        m->angle_abs_valid = true;
    }
    else
    {
        int32_t delta = (int32_t)raw - (int32_t)m->angle;
        int32_t abs;

        if (delta >  (int32_t)MOTOR_COUNTS_HALF_REV) { delta -= (int32_t)MOTOR_COUNTS_PER_REV; }
        else if (delta < -(int32_t)MOTOR_COUNTS_HALF_REV) { delta += (int32_t)MOTOR_COUNTS_PER_REV; }

        abs = m->angle_abs + delta;

        /* 饱和而不是溢出（正常用不到） */
        if (abs >  0x3FFFFFFF) { abs =  0x3FFFFFFF; }
        else if (abs < -0x3FFFFFFF) { abs = -0x3FFFFFFF; }

        m->angle_abs = abs;
    }

    m->angle   = raw;
    m->rpm     = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    m->current = (int16_t)(((uint16_t)data[4] << 8) | (uint16_t)data[5]);
    m->temp    = data[6];
    m->rx_count++;
    m->rx_tick = m->tick;
}

bool Motor_IsOnline(const Motor_t *m)
{
    /* 一帧都没收到不能算在线：否则上电前 100ms 会拿"转速 0"去闭环 */
    return (m->rx_count != 0U) &&
           ((m->tick - m->rx_tick) <= (uint32_t)MOTOR_RX_TIMEOUT_MS);
}

int16_t Motor_GetRpm(const Motor_t *m)
{
    if (!Motor_IsOnline(m)) { return 0; }
    return m->rpm;
}
