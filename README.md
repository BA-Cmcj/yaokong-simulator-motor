# YAYA — 遥控电机工程（M3508 + GM6020）

在 `F:\DJTEST` 电机底座上做的**遥控工程**：左摇杆控 M3508，右摇杆控 GM6020，
上下 = 速度、左右 = 角度，自动切换不用开关，上电不自启。

- MCU：STM32H723VGT6，HSI 64 MHz，FDCAN1 Classic 1 Mbps（PD0/PD1）
- 电机：GM6020 ID1（0x1FF / 0x205）、M3508+C620 ID1（0x200 / 0x201）
- 控制周期：1 kHz（`HAL_GetTick()` 软定时，最多补 10 拍）
- 遥控：DT7/DR16 链路（现在用 rc-tune 插件模拟，接口见 §4）

---

## 1. 摇杆映射

| 输入 | 作用 |
|---|---|
| 滑块 1（面板"1 路输出"，2 档 **0/1**） | **模式开关**：0 = 速度模式，1 = 角度模式 |
| 左摇杆 → M3508 / 右摇杆 → GM6020 | 两颗电机的轴各自独立 |
| 上下（Y） | **速度模式**：中位停；上/下 = 正/反；3508 500 ~ 1500 转子 rpm，6020 60 ~ 320 rpm |
| 左右（X） | **角度模式**：中位 0°；左/右 = 负/正；满偏 ±360° |

- **模式只认开关**：速度模式里左右轴不起作用，角度模式里上下轴不起作用。
- **死区** ±60（±1000 里）。刚出死区给最小速度（角度从 0° 连续增长），满偏给最大值。
- **转速斜坡** 3000 rpm/s：键盘/鼠标一下打满时目标不会阶跃。
- **回中行为**：速度模式回中 = 停；角度模式回中 = 目标回 0°（`RC_ANGLE_CENTER_HOLD`
  改成 1 则松手保持原地，像舵机）。
- 0° = **进入角度模式（或解锁）时电机所在的位置**：每次切到角度模式都会把当前位置
  清成 0°，速度模式转了多少圈都不影响角度模式，不会出现"回零要倒好几圈"。
  角度模式内部仍是多圈连续、可正可负，掉电不保存。

---

## 2. 安全线（别删）

1. **上电不自启**：上电 `run=0`；要"接收机在线 + 面板使能 + 两个摇杆都回过中"才解锁。
2. **断链 = 停**：`g_rc` 的 `enabled/link_valid/stopped` 任一不对，`run` 立刻回 0；
   `sequence` 超过 500 ms 不变（面板/调试会话整个挂掉）也判掉线；
   面板断流时 rc-tune 看门狗还会主动写安全值。
3. **反馈超时 = 0**：`Motor_IsOnline()` 超过 100 ms 没收到反馈，输出强制 0。
4. **`Motors_Init()` 必须在 `HAL_FDCAN_Start()` 之前**（全局滤波只允许 READY 状态）。
5. **`HAL_FDCAN_RxFifo0Callback` 全工程只有 motors.c 里一个定义**。
6. **C620 在 MCU 停发后会保持最后一帧电流**：调试器暂停/复位时电机可能"转一下"或
   维持旧力矩——**调试时手边一定留电源开关**。

---

## 3. 构建 / 烧录 / 回归

```bat
cd /d F:\YAYA

:: 编译（Debug 给 Live Watch / rc-tune 用，Release 烧录用）
cmake --preset Debug   && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release

:: 烧录（ST-Link）
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg ^
        -c "program build/Debug/YAYA.elf verify reset exit"

:: 不接板子的 PC 回归（11 组场景，退出码 0 = 全过）
cd tools\host_test && build_and_run.bat
```

工具链：`C:\toolchain\arm-gnu`、`C:\toolchain\cmake`、`C:\toolchain\ninja`、
`C:\toolchain\openocd`（已入 PATH）；PC 端 gcc 在 `F:\MinGW\bin`。

当前大小：Debug 31852 B / 3.04%，Release 18452 B / 1.76%，零告警。

---

## 4. 遥控链路

### 4.1 现在：rc-tune 插件（没有接收机硬件）

VSCode 的 `rc-tune` 通过 MCU AI Debug 的 OpenOCD 会话**直接写 RAM 里的 `g_rc`**
（`RC_State_t`，定义见 `User/Inc/remote_control.h`）：

- 面板"使能"→ `g_rc.enabled = 1`；急停 → `g_rc.stopped = 1`
- 两个摇杆 → `g_rc.axes[0..3]`（左X、左Y、右X、右Y，±1000，上/右为 +）
- **模式开关 = 滑块 1**：面板里加一个"分档滑块"，档位值填 `0, 1`，输出通道选 1 →
  `g_rc.sliders[0]`；0 = 速度，非 0 = 角度（`RC_MODE_SLIDER` 可改通道）
- 滑块 2~4 → `g_rc.sliders[1..3]`，本工程暂未使用，留给扩展功能
- 插件需要带 DWARF 的 ELF，所以**用 Debug 构建**；Release 是 `-g0`，找不到 `g_rc`。

### 4.2 以后：真接收机

`RC_Init(115200U)` 已在 `main.c` 的 USER CODE 2 里调用，占用 **UART8：PE0=RX，
PE1=TX，115200 8N1**，`TIM5` 做 1 ms 计时（驱动自带，不经过 HAL MSP）。

- 现在 `remote_control.c` 解析的是**模拟协议**：20 字节，`A5 5A` 帧头 + 4 轴 int16
  + 4 路滑块 + CRC16（见 `RC_ProcessByte`）。
- 真 DR16 是 **100 kbps、反相、18 字节 DBUS 帧**，换硬件时只改 `remote_control.c`
  的解析层（`RC_ProcessByte` / `valid` / `publish`），上层 `g_rc` 接口不用动。
- 插件写 RAM 和串口收帧**不要同时用**：接真接收机时把插件关掉；只用插件时，
  没有串口数据，`g_rc` 就是插件写的值。

---

## 5. 参数在哪

| 要改什么 | 文件 | 宏 |
|---|---|---|
| 死区、速度范围、角度范围、斜坡、方向 | `User/Inc/rc_map.h` | `RC_DEADZONE`、`M3508_RPM_MIN/MAX`、`GM6020_RPM_MIN/MAX`、`RC_ANGLE_MAX_DEG`、`RC_RPM_SLEW`、`*_SIGN` |
| 回中是否保持角度 | `User/Inc/rc_map.h` | `RC_ANGLE_CENTER_HOLD`（0 回零 / 1 保持） |
| 电机 PID、限幅、保持锁 | `User/Inc/motors.h` | `*_SPEED_KP/KI`、`*_ANGLE_KP/KI`、`*_OUT_LIMIT`、`*_ANGLE_HOLD` |
| 角度模式跟踪速度上限 | `User/Inc/motors.h` | `*_ANGLE_MAX_RPM` |
| 掉线超时、保持锁窗口 | `User/Inc/motor.h` | `MOTOR_RX_TIMEOUT_MS`、`MOTOR_HOLD_*` |

> 电机装反了：把 `rc_map.h` 里对应的 `*_SPEED_SIGN` / `*_ANGLE_SIGN` 改成 `-1`。

---

## 6. Live Watch 监视变量

| 变量 | 含义 |
|---|---|
| `g_*_rpm` / `g_*_rpm_target` | 实测转速 / 当前有效转速目标（转子 rpm） |
| `g_*_angle_deg` | 连续角度（度，相对当前角度基准，多圈） |
| `g_*_angle_turn` | 单圈角度（度，0~360） |
| `g_*_angle_error` | 角度误差（度） |
| `g_*_cmd` | 本拍输出（6020 电压 / 3508 电流） |
| `g_*_state` | 0 停 / 1 速度 / 2 角度 / 3 角度保持锁 |
| `g_*_online` / `g_*_rx_count` | 反馈正常 / 收到的帧数（正常每秒 +1000） |
| `g_*_current` / `g_*_temp` | 反馈电流原始值 / 温度 |
| `g_*_i_speed` / `g_*_i_angle` | 两个环的积分量 |
| `g_m3508_rpm_out` | 输出轴转速（= 转子 / 19.2） |
| `g_rc_ok` / `g_rc_armed` | 链路可用 / 已解锁 |
| `g_rc_map_enable` | 1 遥控（默认）；**0 = 调试模式**，`rc_map` 不写 `g_*`，可以手改目标 |
| `g_can_*` | 总线诊断（rx_total / rx_unknown / tx_fail / busoff_cnt / last_rx_id） |

**不想接遥控、只想台架转**：把 `g_rc_map_enable` 写成 0，然后手动改
`g_m3508_run=1`、`g_m3508_mode`、`g_m3508_target_rpm` / `g_m3508_target_deg`
（6020 同理）。

---

## 7. 代码结构

```
User/
  Inc/  motor.h  motors.h  pid.h        —— 电机底座（来自 DJTEST，注释简化）
        remote_control.h                —— DR16/DT7 链路（工作区原文件）
        rc_map.h                        —— 摇杆 -> 电机目标的参数
  Src/  motor.c  motors.c  pid.c
        remote_control.c                —— 链路（原文件，未改）
        rc_map.c                        —— 映射 + 解锁/断链逻辑
Core/                                   —— CubeMX 生成（FDCAN/时钟/GPIO）
tools/host_test/                        —— PC 回归（同一套 motor/motors/pid/rc_map）
```

数据流：`g_rc`（链路）→ `rc_map.c` → `g_*_run/mode/target` → `motors.c` →
`motor.c`（闭环）→ CAN 帧；同时回填 `g_*` 监视变量。

---

## 8. 已知限制

- 实机未验证：PID 参数沿用 DJTEST 的台架整定值，装上负载后要重新调。
- M3508 低速起步慢（3.5/8 低增益下 10~30 rpm 要 1~3 s），这是"顺滑优先"的取舍。
- 6020 上限 320 rpm，摇杆再大也只会到 320（`GM6020_MAX_RPM` 限幅）。
- 角度基准在解锁/切角度模式时清零（纯软件），掉电不保存；要断电保持得加多圈编码器或限位开关。
- `RC_ANGLE_CENTER_HOLD=0` 时松手会回 0°（行程较长时注意周围空间）。
- 摇杆回中才能解锁：上电时如果某个轴不在中位，`run` 会一直是 0，把摇杆松开即可。
