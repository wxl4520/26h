# 车载平衡滚球控制系统

> 全国大学生电子设计竞赛（电赛）参赛项目。基于 TI MSPM0G3507 单片机，实现小车循迹/直行、车载钢球平衡、钢球定点移动等一系列任务。

<p align="center">
  <img src="docs/images/IMG_20260801_144509.jpg" width="700" alt="车载平衡滚球控制系统实物图">
</p>

---

## 一、项目简介

本系统以 TI MSPM0G3507（ARM Cortex-M0+）为核心，构建一台两轮差速小车。车上搭载一根由无刷云台电机驱动的**摆杆（滚球轨道/水管）**，钢球在轨道上滚动，通过**摄像头视觉**实时检测钢球位置（像素坐标），再由无刷电机调整轨道倾角，实现对钢球的闭环平衡与定点控制。

系统同时具备：

- 两轮差速驱动 + 编码器测速，实现速度闭环；
- 陀螺仪航向角闭环，保证直线行驶；
- 灰度传感器循迹，实现循迹行驶；
- 按键 + OLED 人机交互，可选择题号、调整参数、触发任务；
- 6 个比赛任务的状态机调度。

---

## 二、题目要求与任务说明

系统通过 `Param.Key0num`（题号）与 `Param.Key1num`（启动标志）选择题号并运行，共 6 个任务：

| 任务 | 功能 | 简要说明 |
| :--: | :-- | :-- |
| Task1 | A→A（20s 内） | 两轮同步平滑加速起步，陀螺仪角度环保持 0.2° 直行；行驶一定里程后切入循迹，到达目标里程后减速停车并冻结时间 |
| Task2 | A→B | S 曲线平滑加速，带加速度前馈补偿；车载钢球实时稳定在轨道中心，到达目标里程后 S 曲线减速停车 |
| Task3 | A→A（30s 内） | 与 Task2 类似，中途切换循迹，折返并稳定停车 |
| Task4 | 钢球定点移动 | 小车静止，钢球从中心 O → +5cm → 折返 → -5cm 并稳定（总时长 ≤5s） |
| Task5 | 钢球标定/平衡 | 通过摄像头 `dx` 偏差驱动摆杆围绕标定水平角运动，将钢球稳定在轨道中心 |
| Task6 | 钢球稳定 | 将钢球稳定控制在管道中心（像素目标 = 摄像头中心） |

各任务均采用**有限状态机（`step`）** 实现，配合 10ms 定时中断完成实时控制。

---

## 三、硬件平台

### 3.1 主控

- **MCU**：TI MSPM0G3507（ARM Cortex-M0+）
- **开发环境**：TI Code Composer Studio（CCS）+ SysConfig 图形化配置（`ti_msp_dl_config.c/h`）

### 3.2 执行器

| 器件 | 用途 |
| :-- | :-- |
| 直流减速电机 ×2 | 两轮差速驱动 |
| 编码器（30:1 减速、13 线、2 倍频 = 780 脉冲/圈） | 轮速与里程测量 |
| 无刷云台电机（轮趣 F32C，UART 通信） | 驱动摆杆（Y 轴）倾角，控制钢球 |

### 3.3 传感器

| 器件 | 用途 |
| :-- | :-- |
| 摄像头（UART 视觉数据） | 检测钢球位置 `x`、中心偏移 `dx` |
| 汇电籽-601 陀螺仪（UART） | 航向角（yaw）闭环，保证直行 |
| 灰度传感器 ×8（`H[8]`） | 循迹 |
| VL53L0X / WIT / BNO08X / LSM6DSV16X / IMU660RB 等 | 备选测距与姿态传感器驱动（工程中已集成多套驱动） |

### 3.4 显示与交互

- **OLED**（硬件 I2C 为主，另集成硬件/软件 SPI、软件 I2C 多套驱动）
- **按键 ×5**（KEY0 ~ KEY4）：选择题号、启动/停止、参数调节、翻页

---

## 四、系统总体架构

```
                         ┌─────────────────────────────────────┐
                         │           主循环 main()             │
                         │  · 按键扫描（10ms）                 │
                         │  · 任务状态机（task1~task6）        │
                         │  · 钢球稳定控制（10ms 触发）        │
                         │  · BLDC 反馈请求（50ms）            │
                         │  · OLED 刷新（100ms）               │
                         └───────────────┬─────────────────────┘
                                         │ tick_ms（SysTick 1ms）
                     ┌───────────────────┴──────────────────────┐
                     │          TIMER0 中断（10ms）              │
                     │ · 编码器读速 / 里程                       │
                     │ · TS 平滑调速                             │
                     │ · 角度环 / 循迹环                         │
                     │ · 置位钢球控制标志                         │
                     │ · PID → PWM 输出                          │
                     └───────────────────┬──────────────────────┘
                                         │
        ┌────────────┬──────────────┬────┴─────┬─────────────┬──────────────┐
     直流电机       编码器        灰度传感器   陀螺仪(航向)  摄像头(钢球)   BLDC摆杆
   (差速驱动)    (速度/里程)     (循迹)      (角度环)      (位置反馈)    (倾角执行)
```

**控制链路**：

- 小车运动：`目标速度 → 速度环 PID → PWM → 电机 → 编码器反馈`
- 直行：`航向角环 PID → 差速 → 两轮速度目标`
- 循迹：`灰度位置环 PID → 差速`
- 钢球平衡：`摄像头 dx 偏差 → 位置/速度 PID + 前馈 → 摆杆倾角 → BLDC 电机`

---

## 五、软件设计

### 5.1 模块划分

| 模块 | 文件 | 功能 |
| :-- | :-- | :-- |
| 主程序 | `main.c` / `main.h` | 系统初始化、主循环调度 |
| 任务调度 | `mytask.c` / `mytask.h` | 6 个任务状态机 + 钢球稳定控制 + OLED/参数页 |
| PID 控制器 | `pid.c` / `pid.h` | 速度环、角度环、循迹环、钢球位置环 |
| 直流电机 | `Motor.c` / `Motor.h` | 电机初始化、PWM 输出、平滑调速（TS）、角度串级 |
| 无刷电机 | `bldc_motor.c` / `bldc_motor.h` | 轮趣 F32C 云台电机 UART 驱动 |
| 编码器 | `Encoder.c` / `Encoder.h` | 轮速、里程测量 |
| 按键 | `key.c` / `key.h` | 按键扫描、短按/长按检测 |
| 灰度 | `Grayscale.c` / `Grayscale.h` | 循迹位置计算 + 快/中/慢速循迹 PID |
| 串口 | `UART.c` / `UART.h` | 格式化打印、钢球视觉数据接收 |
| 定时器 | `Timer.c` / `Timer.h` | 10ms 中断服务 |
| 陀螺仪 | `gyro_huidianzi.c` / `gyro_huidianzi.h` | 汇电籽-601 姿态 UART 驱动 |
| 驱动库 | `Drivers/` | OLED / MSPM0 时钟中断 / WIT / VL53L0X / LSM6DSV16X / IMU660RB / BNO08X 等 |

### 5.2 控制时序

| 周期 | 触发源 | 处理内容 |
| :-- | :-- | :-- |
| 1ms | SysTick | 系统时基 `tick_ms` |
| 10ms | TIMER0 中断 | 编码器、平滑调速、角度/循迹、钢球控制标志、PID→PWM |
| 10ms | 主循环（软定时） | 按键扫描、灰度状态 |
| 10ms | 主循环（由中断标志触发） | 钢球稳定控制 `Ball_Stabilize_Control()` |
| 50ms | 主循环（软定时） | 请求 BLDC 机械角反馈 |
| 100ms | 主循环（软定时） | OLED 刷新 |

### 5.3 主循环结构

主循环采用**非阻塞软定时**方式组织，核心流程（见 `main.c`）：

1. 扫描按键与灰度，处理题号选择、任务启动、参数调节、页面切换；
2. 调用 `Task_RuntimeUpdate()` 更新运行计时；
3. 当 `Key1num == 1`（任务已启动）时，根据题号执行对应 `taskN()`；
4. 当 10ms 中断置位 `ball_control_tick` 且 `Flag.Ball` 使能时，执行钢球稳定控制；
5. 周期性请求 BLDC 反馈、刷新 OLED。

---

## 六、控制算法

### 6.1 PID 控制器

`pid.c` 提供 `P_realize / PI_realize / PID_realize` 以及专用实现 `Xunji_PID_realize / Angle_PID_realize / Ball_PID_realize`，结构体 `PID_Struct` 包含限幅、误差放大等参数。系统中实例化：

- `Motor1_Speed_PID` / `Motor2_Speed_PID`：轮速闭环；
- `gyro_Yaw_PID`：航向角闭环（直行）；
- `xunji_PID`：循迹位置闭环；
- `Ball_PID`：钢球位置环。

### 6.2 钢球稳定控制（核心）

钢球平衡采用**摄像头视觉反馈 + 无刷电机摆杆倾角执行**的闭环结构：

1. **位置检测**：`Ball_Vision_GetSnapshot()` 读取摄像头数据，得到钢球像素位置 `x` 与相对中心的偏差 `dx`；
2. **滤波**：对 `dx` 与钢球速度进行一阶低通滤波（`BALL_TASK5_DX_FILTER_ALPHA` 等）；
3. **控制律**：`Task5_Control()` 计算
   - P 项（位置误差，`Task5_PositionTerm`）
   - D 项（钢球速度阻尼，`Task5_SpeedTerm`）
   - I 项（积分，带中心衰减与区间限制）
   - 各任务（Task4/Task5）的专属增益、死区、限幅与前馈补偿；
4. **角度映射**：`目标摆杆角 = 标定水平角 - 控制量`，经限幅与斜率限制（Slew）后，通过 `BLDC_SetSingleTurnPos()` 下发单圈绝对位置；
5. **前馈**：Task2/Task3 在加减速时叠加加速度前馈（`task2_ball_ff_angle_deg`），抑制钢球在车体变速时的滑动。

钢球控制相关关键参数集中在 `mytask.h`（`BALL_TASK*` 系列宏），如标定水平角 `BALL_LEVEL_ANGLE_DEG = 135.0°`、像素中心 `PIPE_CENTER_X = 655`、±5cm 像素 `PIXEL_POS_5CM / PIXEL_NEG_5CM` 等。

### 6.3 小车速度 / 角度 / 循迹控制

- **速度环**：目标速度 → `Motor1/2_Speed_PID` → PWM，`TS_Start()` 实现平滑加速；
- **角度环**：`gyro_Yaw_PID` 保持目标航向角，输出差速叠加到两轮速度目标（`Angle_Speed_Control()`）；
- **循迹环**：灰度传感器计算黑线位置，`Gray_PID_Fast/Medium/Slow` 分档控制。

---

## 七、目录结构

```
26h/
├── README.md                        # 本文档
├── docs/
│   └── images/                      # 实物图、演示图等资源
└── mycode/                          # CCS 工程根目录
    ├── main.c / main.h              # 主程序
    ├── mytask.c / mytask.h          # 任务状态机 + 钢球稳定控制
    ├── pid.c / pid.h                # PID 控制器
    ├── Motor.c / Motor.h            # 直流电机驱动
    ├── bldc_motor.c / bldc_motor.h  # 无刷云台电机驱动
    ├── Encoder.c / Encoder.h        # 编码器
    ├── Grayscale.c / Grayscale.h    # 灰度循迹
    ├── key.c / key.h                # 按键
    ├── UART.c / UART.h              # 串口 / 视觉数据
    ├── Timer.c / Timer.h            # 定时器
    ├── gyro_huidianzi.c / .h        # 汇电籽陀螺仪
    ├── Debug/ti_msp_dl_config.c/h   # SysConfig 外设配置
    └── Drivers/                     # 外设驱动库
        ├── MSPM0/                   # 时钟、中断
        ├── OLED_* /                 # OLED 多套驱动
        ├── WIT/                     # 维特智能 IMU
        ├── VL53L0X/                 # TOF 激光测距
        ├── LSM6DSV16X/              # 六轴 IMU
        ├── IMU660RB/                # IMU + Madgwick 姿态融合
        └── BNO08X_UART_RVC/         # BNO08X IMU
```

---

## 八、关键参数

| 参数 | 值 | 含义 |
| :-- | :-- | :-- |
| `WheelPerimeterMM` | 215 mm | 轮子周长 |
| `UnitPulseCount` | 780 | 每圈脉冲数（30×13×2） |
| `BALL_CONTROL_PERIOD_MS` | 10 | 钢球控制周期 |
| `BALL_LEVEL_ANGLE_DEG` | 135.0° | 摆杆标定水平角 |
| `PIPE_CENTER_X` | 655 | 轨道中心像素坐标 |
| `PIXEL_POS_5CM` / `PIXEL_NEG_5CM` | 445 / 875 | ±5cm 对应像素 |
| `TASK1_STOP_DISTANCE` | 63.3 | Task1 停车里程 |
| `TASK2_TRAVEL_DISTANCE` | 16.1 | Task2 行驶里程 |
| `TASK3_TRAVEL_DISTANCE` | 63.1 | Task3 行驶里程 |
| `k_vel_ff` | 0.0042（可调） | 钢球速度阻尼前馈系数 |

> 停车距离（`TASK1/2/3_STOP_DISTANCE`）可通过按键进入参数页实时调节。

---

## 九、按键操作说明

| 按键 | 功能 |
| :-- | :-- |
| KEY0 | 选择题号（`Key0num` 循环 0~6）；参数页中切换选项 |
| KEY1 | 启动/停止任务；参数页中正向调节 |
| KEY2 | 停止任务并调整摆杆目标角；参数页中反向调节 |
| KEY3 | 标定水平角微调 / 调节速度前馈系数；参数页确认 |
| KEY4 | 主界面 ↔ 参数页切换 |

OLED 主界面显示：题号/任务状态 `T:R:S`、视觉有效标志与钢球 `X/DX`、目标角与当前摆杆角、运行时间等。

---

## 十、编译与烧录

1. 使用 **TI Code Composer Studio** 打开工程根目录 `mycode/`（`.ccsproject`）；
2. 目标器件为 **LP_MSPM0G3507**（`empty_LP_MSPM0G3507_nortos_ticlang`）；
3. 编译工程并烧录到 MSPM0G3507 开发板；
4. 上电后通过按键选择题号并启动对应任务。