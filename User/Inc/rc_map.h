/**
 * rc_map.h — 遥控摇杆 -> 电机目标的映射（DR16/DT7 风格，4 个轴 + 1 个模式开关）
 *
 * 映射规则（每颗电机独立，模式由滑块 1 选）：
 *   左摇杆 -> M3508     右摇杆 -> GM6020
 *     模式开关（g_rc.sliders[0]，面板"1 路输出"）：0 = 速度模式，1 = 角度模式
 *     速度模式（只认上下）：中间停，上/下 = 正/反，|满偏| = 最大转速；左右不用
 *     角度模式（只认左右）：中位 0°，左/右 = 负/正，满偏 = ±360°；上下不用
 *
 * 安全：
 *   - run 只在"接收机在线 + 使能 + 未被急停 + 两个摇杆都回过中"时才置 1；
 *     上电默认 run=0，不会自启。
 *   - 链路断（rc-tune 看门狗写 stopped/link_valid=0）-> run 立即回 0。
 *
 * 角度基准：0° 由电机层维护——解锁 / 切到角度模式时把当前位置清 0
 *   （motor.h 的 angle_zero_req），所以速度模式转多少圈都不影响角度模式。
 */
#ifndef __RC_MAP_H
#define __RC_MAP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ---------- 摇杆 ---------- */
#define RC_FULL_SCALE           1000.0f     /* 面板满偏输出 ±1000 */
#define RC_DEADZONE             60          /* 中位死区（±1000 里的一格） */

/* ---------- 模式开关 ---------- */
/* 面板里一个 2 档滑块（档位值 0 / 1，输出通道 1）：
 *   g_rc.sliders[0] == 0 -> 速度模式；非 0 -> 角度模式 */
#define RC_MODE_SLIDER          0U          /* 0 = 面板"1 路输出" */

/* ---------- 速度范围（摇杆刚出死区 = MIN，满偏 = MAX） ---------- */
#define M3508_RPM_MIN           500         /* 转子 rpm */
#define M3508_RPM_MAX           1500
#define GM6020_RPM_MIN          60
#define GM6020_RPM_MAX          320         /* 6020 空载约 320，别超 */

/* ---------- 角度 ---------- */
#define RC_ANGLE_MAX_DEG        360.0f      /* 满偏 = ±360°（0° = 进角度模式时的位置） */

/* 摇杆回中时角度目标怎么走：
 *   0 = 回 0°（摇杆就是刻度尺，松手回零）
 *   1 = 保持上次角度（松手停在原地，像舵机） */
#define RC_ANGLE_CENTER_HOLD    0

/* ---------- 链路 ---------- */
/* g_rc.sequence 多久不变就判链路卡死（ms）。rc-tune 使能后每 20ms 发一帧，
 * 正常时 sequence 一直在变；调试会话整个挂掉时用它兜底，别让电机按旧目标一直跑。
 * 留得比桥接自己的看门狗（300ms）宽，避免 SWD 写入偶发变慢时误判。 */
#define RC_LINK_TIMEOUT_MS      500

/* ---------- 平滑 ---------- */
/* 转速目标斜坡（rpm/s）。键盘/鼠标一下子打满时，目标不会阶跃 */
#define RC_RPM_SLEW             3000.0f

/* ---------- 方向（电机装反了就改对应符号为 -1） ---------- */
#define M3508_SPEED_SIGN        (+1)
#define M3508_ANGLE_SIGN        (+1)
#define GM6020_SPEED_SIGN       (+1)
#define GM6020_ANGLE_SIGN       (+1)

/* ---------- 监视 / 调试 ---------- */

/* 0 = 调试模式：RcMap_Task1ms 完全不碰 g_*，可以用 Live Watch 手改电机目标
 * 1 = 正常遥控（上电默认） */
extern volatile uint8_t g_rc_map_enable;

extern volatile uint8_t g_rc_ok;        /* 1 = 接收机在线、已使能、未急停 */
extern volatile uint8_t g_rc_armed;     /* 1 = 已解锁（摇杆回过中） */

/** 上电初始化：停机、速度模式 */
void RcMap_Init(void);
/** 每 1ms 调一次（在 Motors_Task1ms 之前）：读 g_rc -> 写 g_* 目标 */
void RcMap_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __RC_MAP_H */
