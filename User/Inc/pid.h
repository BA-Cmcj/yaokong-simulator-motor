/**
 * pid.h — 位置式 PID（通用，不碰硬件）
 *
 *   输出 = kp*误差 + ki*∫误差dt - kd*d测量值/dt
 *
 * 三个要点：
 *   1) 误差由调用者算好再传进来（角度是循环量，调用者先做最短路径/线性处理）；
 *   2) 微分作用在测量值上，目标阶跃不会打尖峰；
 *   3) 积分分离：|误差| > i_band 时不积分；此时若积分与误差反号（已过冲），
 *      直接清积分，避免"高速回不来"。
 */
#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
    float kp;          /* 比例 */
    float ki;          /* 积分（输出 / (误差·秒)） */
    float kd;          /* 微分（输出 / (测量值/秒)） */

    float i_band;      /* 积分分离带（单位同误差）；<=0 = 一直积分 */

    float integral;    /* 积分累积量 */
    float prev_meas;   /* 上一次测量值（算微分） */
    uint8_t primed;    /* 复位后第一次调用只记基准，微分给 0 */

    float out_max;     /* 输出绝对值上限 */
    float int_max;     /* 积分累积量上限（= out_max / ki） */
} PID_t;

/** 初始化。out_max：输出上限；i_band：积分分离带，0 = 不分离 */
void  PID_Init(PID_t *pid, float kp, float ki, float kd,
               float out_max, float i_band);

/** 清积分和历史值（换模式、停机、重新开始时调用） */
void  PID_Reset(PID_t *pid);

/** 算一次。error = 目标 - 实测；meas = 实测值（微分用）；dt = 周期（秒） */
float PID_Calc(PID_t *pid, float error, float meas, float dt);

#ifdef __cplusplus
}
#endif

#endif /* __PID_H */
