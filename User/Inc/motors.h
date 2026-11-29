/**
 * motors.h — 两颗电机的参数、g_* 监视变量、初始化/1ms 接口
 *
 *   GM6020（内置驱动）：控制帧 0x1FF 槽 0，反馈 0x205，输出 = 电压
 *   M3508 + C620     ：控制帧 0x200 槽 0，反馈 0x201，输出 = 电流
 *   两颗都是 ID 1，帧和字节不重叠，所以没有防冲突代码。
 *
 * ⚠️ 两种电机的输出单位不同，参数不能混用：
 *      GM6020：电压 ±24000 ≈ ±19.2V（协议上限 ±30000）
 *      M3508 ：电流 ±13000 ≈ ±15.9A（协议上限 ±16384 = 20A）
 *
 * 数据流：
 *      遥控（rc_map.c）-> g_*_run / g_*_mode / target -> Motors_Task1ms()
 *      -> motor.c 算输出 -> CAN 发帧 -> g_* 监视变量（调试器直接看）
 */
#ifndef __MOTORS_H
#define __MOTORS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "motor.h"

/* ==========================================================================
 *  GM6020 参数（要调的就改这里）
 * ========================================================================== */

#define GM6020_OUT_LIMIT        24000       /* 电压限幅（协议上限 30000） */
#define GM6020_FF_GAIN          94.0f       /* 前馈：1 rpm 约需多少电压（30000/320） */

#define GM6020_SPEED_KP         70.0f
#define GM6020_SPEED_KI         300.0f
#define GM6020_SPEED_KD         0.0f
#define GM6020_SPEED_I_BAND     25.0f       /* 积分分离带（rpm） */

#define GM6020_ANGLE_KP         0.05f
#define GM6020_ANGLE_KI         0.05f
#define GM6020_ANGLE_KD         0.0f
#define GM6020_ANGLE_I_BAND     80.0f       /* 积分分离带（编码器计数） */

#define GM6020_ANGLE_HOLD       0           /* 保持锁：6020 摩擦小，关 */
#define GM6020_ANGLE_MAX_RPM    120         /* 角度环输出的最大跟踪转速 */
#define GM6020_MAX_RPM          320         /* 空载最高转速 */

/* ==========================================================================
 *  M3508 + C620 参数
 *
 *  低增益（3.5/8）才顺滑：试过 20/100 会让低速起步快，但实机"总是抖、换向急刹"。
 *  代价是 10~30 转子 rpm 起步慢（1~3s），这是已知取舍。
 * ========================================================================== */

#define M3508_OUT_LIMIT         13000       /* 电流限幅（协议上限 16384） */
#define M3508_FF_GAIN           0.0f        /* 电流环没有对应的前馈 */

#define M3508_SPEED_KP          3.5f
#define M3508_SPEED_KI          8.0f
#define M3508_SPEED_KD          0.0f
#define M3508_SPEED_I_BAND      2000.0f     /* 积分分离带（转子 rpm），要给宽 */

#define M3508_ANGLE_KP          0.3f
#define M3508_ANGLE_KI          0.2f
#define M3508_ANGLE_KD          0.0f
#define M3508_ANGLE_I_BAND      200.0f      /* 积分分离带（编码器计数） */

#define M3508_ANGLE_HOLD        1           /* 保持锁：减速箱静摩擦大，开 */
#define M3508_ANGLE_MAX_RPM     500         /* 转子 rpm（≈26 输出轴 rpm） */
#define M3508_MAX_RPM           9300        /* 转子空载最高转速 */
#define M3508_GEAR_RATIO        (3591.0f / 187.0f)   /* ≈19.2，只用于显示输出轴 rpm */

/* ==========================================================================
 *  Live Watch 变量
 *
 *  输入（rc_map.c 每 1ms 写；调试模式下也可以手改）：
 *      g_*_run            1 = 运行
 *      g_*_mode           MOTOR_MODE_SPEED(0) / MOTOR_MODE_ANGLE(1)
 *      g_*_target_rpm     速度目标（转子 rpm，正负 = 方向）
 *      g_*_target_deg     角度目标（度，相对当前角度基准，可负）
 *
 *  监视（每 1ms 刷新，只读）：
 *      g_*_rpm            实测转速 rpm（掉线时 0）
 *      g_*_rpm_target     当前有效转速目标
 *      g_*_angle_deg      连续角度（度，相对当前角度基准：解锁/切角度模式时清 0）
 *      g_*_angle_turn     单圈角度（度，0~360）
 *      g_*_angle_error    角度误差（度）
 *      g_*_rpm_error      转速误差
 *      g_*_cmd            本拍输出（电压 / 电流）
 *      g_*_current        反馈电流原始值
 *      g_*_temp           温度 ℃
 *      g_*_online         1 = 反馈正常
 *      g_*_rx_count       收到的反馈帧数（正常每秒约 +1000）
 *      g_*_state          0 停 / 1 速度 / 2 角度 / 3 角度保持
 *      g_*_i_speed        转速环积分
 *      g_*_i_angle        角度环积分
 *      g_m3508_rpm_out    输出轴转速（= 转子 / 19.2）
 *
 *  总线：
 *      g_can_rx_total / g_can_rx_unknown / g_can_tx_fail
 *      g_can_busoff_cnt / g_can_last_rx_id
 * ========================================================================== */

/* 输入 */
extern volatile uint8_t  g_gm6020_run;
extern volatile uint8_t  g_gm6020_mode;
extern volatile int16_t  g_gm6020_target_rpm;
extern volatile float    g_gm6020_target_deg;

extern volatile uint8_t  g_m3508_run;
extern volatile uint8_t  g_m3508_mode;
extern volatile int16_t  g_m3508_target_rpm;
extern volatile float    g_m3508_target_deg;

/* 监视：GM6020 */
extern volatile int16_t  g_gm6020_rpm;
extern volatile int16_t  g_gm6020_rpm_target;
extern volatile float    g_gm6020_angle_deg;
extern volatile int16_t  g_gm6020_angle_turn;
extern volatile float    g_gm6020_angle_error;
extern volatile int16_t  g_gm6020_rpm_error;
extern volatile int16_t  g_gm6020_cmd;
extern volatile int16_t  g_gm6020_current;
extern volatile uint8_t  g_gm6020_temp;
extern volatile uint8_t  g_gm6020_online;
extern volatile uint32_t g_gm6020_rx_count;
extern volatile uint8_t  g_gm6020_state;
extern volatile float    g_gm6020_i_speed;
extern volatile float    g_gm6020_i_angle;

/* 监视：M3508 */
extern volatile int16_t  g_m3508_rpm;
extern volatile float    g_m3508_rpm_out;
extern volatile int16_t  g_m3508_rpm_target;
extern volatile float    g_m3508_angle_deg;
extern volatile int16_t  g_m3508_angle_turn;
extern volatile float    g_m3508_angle_error;
extern volatile int16_t  g_m3508_rpm_error;
extern volatile int16_t  g_m3508_cmd;
extern volatile int16_t  g_m3508_current;
extern volatile uint8_t  g_m3508_temp;
extern volatile uint8_t  g_m3508_online;
extern volatile uint32_t g_m3508_rx_count;
extern volatile uint8_t  g_m3508_state;
extern volatile float    g_m3508_i_speed;
extern volatile float    g_m3508_i_angle;

/* 监视：总线 */
extern volatile uint32_t g_can_rx_total;
extern volatile uint32_t g_can_rx_unknown;
extern volatile uint32_t g_can_tx_fail;
extern volatile uint32_t g_can_busoff_cnt;
extern volatile uint32_t g_can_last_rx_id;

/* ==========================================================================
 *  接口（main.c 只用这三个）
 * ========================================================================== */

/** 初始化：CAN 滤波器 + 接收中断 + 两颗电机的 PID。
 *  **必须在 HAL_FDCAN_Start() 之前调用**（全局滤波只允许 READY 状态）。 */
void Motors_Init(void);

/** 1ms 任务：两颗电机各算一拍 -> 发 0x1FF / 0x200 -> 刷新 g_* 监视变量 */
void Motors_Task1ms(void);

/** 急停：两颗电机指令清零、清 PID，并立刻各发一帧 0 */
void Motors_StopAll(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTORS_H */
