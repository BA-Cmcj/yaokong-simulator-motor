/**
 * pid.c — 位置式 PID：P + I（积分分离/抗饱和）+ D（作用在测量值上）
 */
#include "pid.h"

#define PID_EPSILON     1e-6f

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_max, float i_band)
{
    pid->kp      = kp;
    pid->ki      = ki;
    pid->kd      = kd;
    pid->i_band  = i_band;
    pid->out_max = out_max;

    /* 积分最多贡献一个满输出，再多没有意义 */
    pid->int_max = (ki > PID_EPSILON) ? (out_max / ki) : 0.0f;

    PID_Reset(pid);
}

void PID_Reset(PID_t *pid)
{
    pid->integral  = 0.0f;
    pid->prev_meas = 0.0f;
    pid->primed    = 0U;
}

float PID_Calc(PID_t *pid, float error, float meas, float dt)
{
    float p;
    float d = 0.0f;
    float out;
    uint8_t integrate = 1U;

    /* P */
    p = pid->kp * error;

    /* D：作用在测量值上。复位后第一拍只记基准，避免假冲击 */
    if (pid->primed == 0U)
    {
        pid->prev_meas = meas;
        pid->primed    = 1U;
    }
    else if (dt > 0.0f)
    {
        d = -pid->kd * (meas - pid->prev_meas) / dt;
    }
    pid->prev_meas = meas;

    /* I：先决定这一拍能不能积分
     *   |误差| > i_band 时：
     *     积分与误差同号 -> 不攒（防饱和）；
     *     积分与误差反号 -> 已过冲/目标大幅下调，直接清零，让 P 全力拉回。 */
    if ((pid->i_band > 0.0f) &&
        ((error > pid->i_band) || (error < -pid->i_band)))
    {
        if ((error * pid->integral) >= 0.0f)
        {
            integrate = 0U;
        }
        else
        {
            pid->integral = 0.0f;
            integrate     = 0U;
        }
    }

    out = p + (pid->ki * pid->integral) + d;

    /* 输出已顶到限幅、误差还在同方向推：不能再积 */
    if (integrate != 0U)
    {
        if (((out >= pid->out_max) && (error > 0.0f)) ||
            ((out <= -pid->out_max) && (error < 0.0f)))
        {
            integrate = 0U;
        }
    }

    if (integrate != 0U)
    {
        pid->integral += error * dt;

        if (pid->integral > pid->int_max)       { pid->integral = pid->int_max; }
        else if (pid->integral < -pid->int_max) { pid->integral = -pid->int_max; }

        out = p + (pid->ki * pid->integral) + d;
    }

    /* 输出限幅 */
    if (out > pid->out_max)       { out = pid->out_max; }
    else if (out < -pid->out_max) { out = -pid->out_max; }

    return out;
}
