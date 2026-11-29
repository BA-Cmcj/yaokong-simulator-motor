/**
 * motor.h — 单颗电机的闭环算法（GM6020 / M3508 共用同一份）
 *
 * 两种模式：
 *   速度模式（MOTOR_MODE_SPEED）：目标转速 -> 前馈 + 转速 PI -> 输出
 *   角度模式（MOTOR_MODE_ANGLE）：目标角度 -> 角度 PI -> 目标转速 -> 转速 PI -> 输出
 *
 * 角度对外的单位统一是"度"，0° 是**当前角度基准**：
 *   解锁、或从速度模式切到角度模式时，当前位置自动清成 0°（见 angle_zero_req）。
 *   这样速度模式转了多少圈都不会影响角度模式——不会出现"回零要倒好几圈"。
 *   角度模式内部仍是多圈连续、可正可负、不走最短路径；PID 按编码器计数跑。
 *
 * 保护（本文件里的两条）：
 *   反馈超过 MOTOR_RX_TIMEOUT_MS 没来 -> 输出 0；
 *   输出硬限幅（电压 / 电流由 cfg 给）。
 * run=0 的清零、发帧顺序由调用者（motors.c）负责。
 */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#include "pid.h"

/* ---------- 编码器 / 控制周期 ---------- */

#define MOTOR_COUNTS_PER_REV        8192            /* 12 位单圈编码器 */
#define MOTOR_COUNTS_HALF_REV       4096
#define MOTOR_DEG_PER_COUNT         (360.0f / (float)MOTOR_COUNTS_PER_REV)
#define MOTOR_COUNTS_PER_DEG        ((float)MOTOR_COUNTS_PER_REV / 360.0f)
#define MOTOR_CTRL_DT_S             0.001f          /* 1 kHz */
#define MOTOR_RX_TIMEOUT_MS         100U            /* 掉线判定 */

/* 转速环"反号清积分"的门槛（rpm）：
 * 目标下调/换向时，转速与误差反着走而积分还在推原方向——误差超过这个门限就
 * 把积分清掉，让 P 先刹车；稳态的小误差不动积分（否则会失去静差补偿）。 */
#define MOTOR_SPEED_I_CLEAR_RPM     50.0f

/* 角度目标跳变多少才清角度环积分（编码器计数）：
 * 遥控摇杆是连续变化的，小步改变不动积分（否则每 1ms 清一次，静差补偿永远攒不起来）；
 * 只有阶跃式的大改目标（≈17.6°）才当"重新定位"处理。 */
#define MOTOR_ANGLE_RETARGET_COUNTS 400

/* ---------- 角度"保持锁"（3508 角度模式用） ----------
 * 静止 300ms 后把输出锁成常数，不再 1kHz 调节，避免高频抖动/发烫；
 * 目标一变或位置漂出 RELEASE 窗口就解锁，交回闭环。 */
#define MOTOR_HOLD_SETTLE_MS        300U
#define MOTOR_HOLD_SETTLE_RPM       30              /* 判"静止"的转速窗口（rpm） */
#define MOTOR_HOLD_SETTLE_COUNTS    30.0f           /* 判"静止"的角度窗口（计数，≈1.3°） */
#define MOTOR_HOLD_RELEASE_COUNTS   100.0f          /* 误差超过它解锁（计数，≈4.4°） */
#define MOTOR_HOLD_LPF_SHIFT        8               /* 锁定值的平均速度（1/256） */

/* ---------- 模式 / 状态（Live Watch 里看到的就是这些数字） ---------- */

#define MOTOR_MODE_SPEED            0U
#define MOTOR_MODE_ANGLE            1U

typedef enum
{
    MOTOR_STATE_IDLE  = 0,      /* 停止 / 掉线 */
    MOTOR_STATE_SPEED = 1,      /* 速度模式运行 */
    MOTOR_STATE_ANGLE = 2,      /* 角度模式运行（闭环） */
    MOTOR_STATE_HOLD  = 3       /* 角度模式（输出已锁定） */
} Motor_State_t;

/* ---------- 每颗电机一份：参数（编译期常量，motors.c 里填） ---------- */

typedef struct
{
    int16_t  out_limit;         /* 输出限幅：6020 是电压，3508 是电流 */

    float    ff_gain;           /* 前馈：1 rpm 需要多少输出 */
    float    speed_kp;
    float    speed_ki;
    float    speed_kd;
    float    speed_i_band;      /* 转速环积分分离带（rpm） */

    float    angle_kp;
    float    angle_ki;
    float    angle_kd;
    float    angle_i_band;      /* 角度环积分分离带（编码器计数） */

    uint8_t  angle_hold_enable; /* 1 = 用保持锁（3508），0 = 不用（6020） */
    int16_t  angle_max_rpm;     /* 角度环输出的目标转速上限 */
    int16_t  max_rpm;           /* 目标转速限幅 */
} Motor_Config_t;

/* ---------- 每颗电机一份：本拍输入（motors.c 从 g_* 变量填） ---------- */

typedef struct
{
    uint8_t run;                /* 1 = 运行，0 = 停止（急停/未解锁） */
    uint8_t mode;               /* MOTOR_MODE_SPEED / MOTOR_MODE_ANGLE */
    int16_t target_rpm;         /* 速度模式目标（转子 rpm，正负 = 方向） */
    float   target_deg;         /* 角度模式目标（度，相对当前角度基准，可负） */
} Motor_Input_t;

/* ---------- 每颗电机一份：运行状态 ---------- */

typedef struct
{
    const Motor_Config_t *cfg;

    PID_t         pid_speed;
    PID_t         pid_angle;

    bool          running;      /* run 的锁存值 */
    uint8_t       mode;
    Motor_State_t state;
    float         target_rpm;   /* 本拍有效转速目标（角度环输出可能带小数） */
    int16_t       cmd;          /* 本拍输出 */
    float         last_angle_err;
    int32_t       last_target_counts;
    int16_t       last_target_rpm;

    /* 角度保持锁 */
    bool          hold_active;
    uint16_t      hold_ms;
    float         hold_lpf;
    float         hold_out;

    /* 每拍算好的展示值（motors.c 搬到 g_* 平铺变量） */
    float         angle_deg;         /* 当前连续角度（度，上电位置 = 0） */
    int16_t       angle_turn;        /* 当前单圈角度（度，0~360） */
    float         angle_deg_error;   /* 角度误差（度） */
    int16_t       rpm_error;         /* 转速误差（rpm） */

    /* 中断写、主循环读，必须 volatile */
    volatile uint32_t tick;          /* 1ms 计数 */
    volatile uint32_t rx_count;      /* 收到的反馈帧数 */
    volatile uint32_t rx_tick;       /* 最近一帧的 tick */
    volatile uint16_t angle;         /* 实测单圈编码器 0~8191 */
    volatile int32_t  angle_abs;     /* 多圈累积计数（相对当前角度基准） */
    volatile bool     angle_abs_valid;
    volatile bool     angle_zero_req;/* 请求把当前位置清成 0°（下一帧反馈生效） */
    volatile int16_t  rpm;           /* 实测转速 rpm */
    volatile int16_t  current;       /* 反馈电流原始值 */
    volatile uint8_t  temp;          /* 温度 ℃ */
} Motor_t;

/* ---------- 接口 ---------- */

/** 初始化：记住参数、初始化两个 PID、清状态。上电调一次 */
void Motor_Init(Motor_t *m, const Motor_Config_t *cfg);

/** 1ms 任务：启停/模式锁存 -> 算一拍 -> 返回输出（停机/掉线时返回 0） */
int16_t Motor_Task1ms(Motor_t *m, const Motor_Input_t *in);

/** 停机：清状态、清 PID（不发 CAN，调用者负责发 0） */
void Motor_Reset(Motor_t *m);

/** 反馈帧解析（在 CAN 接收中断里调用） */
void Motor_OnFeedback(Motor_t *m, const uint8_t *data);

/** 反馈是否正常：收到过帧，且最近 100ms 内收到过 */
bool Motor_IsOnline(const Motor_t *m);

/** 实测转速 rpm（掉线时返回 0） */
int16_t Motor_GetRpm(const Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
