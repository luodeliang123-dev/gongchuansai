# 工创赛物流 AGV 技术文档

> STM32F4 + FreeRTOS 底盘控制系统 · 香橙派视觉通信协议 · 麦轮全向移动

---

## 一、项目概述

物流 AGV 自主搬运系统，由 **香橙派 5 Pro（视觉感知）** 和 **STM32F4（底盘控制）** 协同完成物料抓取、搬运、放置全流程。

| 子系统 | 硬件 | 职责 |
|--------|------|------|
| 视觉大脑 | 香橙派 5 Pro | 二维码识别、色环定位、像素误差计算 |
| 底盘控制 | STM32F407 | 麦轮驱动、航向修正、电机反馈 |
| 机械臂 | 总线舵机 + 步进电机 | 夹爪抓取、物料盘旋转、云台俯仰 |
| IMU | I2C 姿态传感器 | Yaw 角实时反馈 |

---

## 二、硬件拓扑

```
                    ┌──────────────┐
                    │  香橙派 5 Pro  │
                    │  /dev/ttyS0   │
                    └──────┬───────┘
                           │ USART3, 115200, 8N1
                           │ (DMA1_Stream1 RX, IDLE 中断)
                    ┌──────▼───────┐
                    │   STM32F407  │
                    │  168MHz HSE  │
                    └──────────────┘
          ┌────────┬────┼────┬────────┬────────┐
          │        │    │    │        │        │
       USART2    UART5  I2C1  TIM1    TIM2    TIM4
      (底盘电机) (遥控)  (IMU) (PE9)   (PA5)   (PD12)
          │                │   舵机1   舵机2   舵机3
       USART6            (夹爪)  (物料盘) (Yaw)
      (云台电机)
```

| 外设 | 引脚 | 用途 |
|------|------|------|
| USART2 | PD5(TX) PD6(RX) | 底盘 4 路步进电机（ZDT 协议） |
| USART3 | PC10(TX) PC11(RX) | 香橙派通信（8 字节定长帧） |
| UART5 | PC12(TX) PD2(RX) | 遥控器接收 |
| USART6 | PC6(TX) PC7(RX) | 云台 2 路步进电机（ZDT 协议） |
| I2C1 | PB6(SCL) PB7(SDA) | IMU 姿态传感器 |
| TIM1_CH1 | PE9 | 夹爪舵机 PWM (50Hz) |
| TIM2_CH1 | PA5 | 物料盘舵机 PWM (50Hz) |
| TIM4_CH1 | PD12 | Yaw 舵机 PWM (50Hz) |

---

## 三、软件架构

### 3.1 RTOS 任务一览

| 任务 | 优先级 | 周期 | 职责 |
|------|--------|------|------|
| `defaultTask` | Normal | 1ms | 空闲（占位） |
| `Motor` (`chassic_task`) | Low | 5ms | 底盘状态机、电机收发、航向修正 |
| `remote_task` | Low | 10ms | 全场任务状态机、视觉指令调度 |
| `gimbal_task` | Low | 5ms | 云台电机控制、舵机角度更新 |
| `pc_control` | Low | 10ms | 香橙派帧接收、协议解析、数据分发 |
| `imu` | Low | 5ms | IMU 姿态读取 (Roll/Pitch/Yaw) |

### 3.2 文件结构

```
Core/
├── Inc/
│   ├── main.h                  HAL 句柄、Error_Handler
│   ├── FreeRTOSConfig.h        FreeRTOS 内核配置
│   ├── stm32f4xx_hal_conf.h    HAL 模块开关、HSE_VALUE=8MHz
│   ├── stm32f4xx_it.h          中断向量声明
│   ├── Motor.h                 电机协议数组、发送接口
│   ├── Sevor.h                 舵机角度宏、设置接口
│   ├── remote.h                遥控变量 (SetVx/SetVy/...)
│   ├── remote_task.h           任务状态机接口
│   ├── chassis_task.h          底盘动作接口 (Chassis_MoveHoldYawStart 等)
│   ├── gimbal_task.h           云台任务接口
│   ├── pc_control_task.h       PC 控制任务接口
│   ├── PC_rx.h                 ** 协议常量 + 全局变量 + 解析接口 **
│   ├── bsp_vofa.h              VOFA 调试接口
│   ├── bsp_vofa_task.h         VOFA 任务接口
│   ├── IMU_task.h              IMU 任务接口
│   ├── imu.h                   IMU 驱动接口
│   └── task_start.h            任务启动接口
│
└── Src/
    ├── main.c                  硬件初始化、FreeRTOS 启动
    ├── freertos.c              FreeRTOS 模板（空）
    ├── stm32f4xx_it.c          中断服务函数
    ├── stm32f4xx_hal_msp.c     HAL MSP 初始化 (DMA/NVIC/GPIO)
    ├── stm32f4xx_hal_timebase_tim.c  TIM7 时基
    ├── Motor.c                 电机协议数组 + 收发驱动
    ├── Sevor.c                 舵机 PWM 占空比设置
    ├── remote.c                遥控变量定义 + Remote_* 写入函数
    ├── remote_task.c           全场任务状态机
    ├── chassis_task.c          底盘分段直行 + 航向修正状态机
    ├── gimbal_task.c           云台 + 舵机控制
    ├── pc_control_task.c       PC 帧消费 + Vision→底盘桥接
    ├── PC_rx.c                 ** 协议解析 + 轮圈换算 + ACK 数组 **
    ├── bsp_vofa.c              UART IDLE 回调 (多路复用)
    ├── bsp_vofa_task.c         VOFA 发送任务
    ├── IMU_task.c              IMU 读取任务
    ├── imu.c                   IMU I2C 驱动
    └── task_start.c            所有 RTOS 任务创建
```

---

## 四、香橙派 ↔ MCU 通信协议

### 4.1 物理层

| 参数 | 值 |
|------|-----|
| 接口 | USART3 |
| 波特率 | 115200 |
| 数据位 | 8 |
| 停止位 | 1 |
| 校验 | 无 |
| 帧长 | **固定 8 字节** |
| MCU 接收方式 | DMA1_Stream1 + IDLE 中断 |

### 4.2 帧结构总览

```
Byte0  Byte1   Byte2  Byte3  Byte4  Byte5  Byte6  Byte7
[HEAD] [....]  [....] [....] [....] [....] [....] [TAIL]
```

| 子系统 | HEAD | TAIL | 用途 |
|--------|------|------|------|
| 二维码扫描 | 0xAB | 0xAF | 赛场任务顺序下发 |
| 原料区抓取 | 0xBB | 0xBF | 位移微调 + 下爪 |
| 暂存区 | 0xCB | 0xCF | 放料 + 重夹装车 |
| 归位区放置 | 0xDC | 0xDF | 精准放置 |
| 归位区叠料 | 0xEA | 0xEF | 叠料回收 |

### 4.3 命令字

| CMD (Byte1) | 含义 | 说明 |
|-------------|------|------|
| 0x03 | 位置移动 | 大步跳格 或 碎步微调 |
| 0x04 | 下爪抓取 | 机械臂下爪 + 闭合气爪 |
| 0x05 | 放下物料 | 气爪打开释放 |
| 0x06 | 摄像头下降 | 命令相机下楼（暂未实现） |

### 4.4 各子系统帧格式

#### 二维码帧 (0xAB ... 0xAF)

```
[0xAB] [放0] [放1] [放2] [装0] [装1] [装2] [0xAF]
         └── 原料区放料顺序 ──┘ └── 暂存区装车顺序 ──┘
         1=红  2=绿  3=蓝
```

MCU 解析后存入：`qr_put_order[3]` / `qr_pick_order[3]`，置 `qr_received = 1`。

#### 控制帧 (0xBB/CB/DC/EA ... 0xBF/CF/DF/EF)

```
[HEAD] [CMD] [XH] [XL] [YH] [YL] [色] [TAIL]
       0x03  └─ X像素误差(int16,大端) ─┘
              └─ Y像素误差(int16,大端) ─┘
                                         颜色ID(1/2/3)
```

- `XH/XL`：X 轴像素误差，大端 int16，补码负数自动还原
- `YH/YL`：Y 轴像素误差，大端 int16
- 示例：X=-2 → `0xFF 0xFE`

### 4.5 MCU → 香橙派 ACK 暗号

4 字节定长，**当前仅定义未启用发送**：

| 暗号 | 数组名 | 字节 |
|------|--------|------|
| 原料区微调就位 | `ACK_GRAB_DONE` | `[0xBC, 0x03, 0x01, 0xBF]` |
| 暂存区放料就位 | `ACK_TEMP_DONE` | `[0xDC, 0x03, 0x01, 0xDF]` |
| 归位区精调就位 | `ACK_RETURN_DONE` | `[0xDC, 0x03, 0x01, 0xDF]` |
| 叠料区微调就位 | `ACK_STACK_DONE` | `[0xEE, 0x03, 0x01, 0xEF]` |

发送方式：`PC_Tx_Send(ACK_GRAB_DONE, 4);`

---

## 五、控制数据流

### 5.1 两套独立控制系统

```
┌─ 遥控 / 旧上位机 ─────────┐   ┌─ 香橙派 Vision ──────────┐
│                            │   │                           │
│ Remote_Chassis_Route()     │   │ PC_Parse_Frame()          │
│   ├─ SetVx                 │   │   ├─ pc_cmd_dx / pc_cmd_dy│
│   ├─ SetVy                 │   │   └─ pc_cmd_move_flag = 1 │
│   ├─ SetVw                 │   │                           │
│   └─ Set_Chassis_Circle    │   │ pc_control_task 处理:      │
│                            │   │   ├─ pc_vx                │
│  chassis_task 轮询消费     │   │   ├─ pc_vy                │
│                            │   │   ├─ pc_vw (=0)           │
│                            │   │   ├─ pc_circle            │
│                            │   │   └─ pc_ready = 1         │
│                            │   │                           │
│                            │   │ remote_task 轮询消费       │
│                            │   │   └─ Chassis_MoveHoldYaw  │
│                            │   │      Start(pc_vx, pc_vy,  │
│                            │   │             pc_circle)    │
└────────────────────────────┘   └───────────────────────────┘
```

### 5.2 Vision 帧处理链路

```
USART3 DMA + IDLE
    │
    ▼
bsp_vofa.c: HAL_UARTEx_RxEventCallback()
    置 pc_rx_done = 1
    │
    ▼
pc_control_task (10ms)
    ├─ memcpy 快照 DMA 缓冲
    ├─ PC_Parse_Frame(buf, 8)
    │   ├─ HEAD=0xAB → pc_parse_qr()     → qr_put_order/pick_order
    │   └─ HEAD=0xBB/CB/DC/EA → pc_parse_ctrl()
    │       ├─ 解 dx/dy (大端→int16)
    │       └─ CMD=0x03:
    │           ├─ PC_Calc_WheelCircles(dx,dy) → pc_target_circle_A~D
    │           └─ pc_cmd_move_flag = 1
    │
    ├─ 检测 pc_cmd_move_flag
    │   ├─ pc_vx = ±VISION_MOVE_SPEED（由 pc_cmd_dy 正负决定）
    │   ├─ pc_vy = ±VISION_MOVE_SPEED（由 pc_cmd_dx 正负决定）
    │   ├─ pc_circle = 四轮圈数均值
    │   ├─ pc_ready = 1        ← 通知 remote_task
    │   └─ pc_cmd_move_flag = 0
    │
    ▼
remote_task (10ms) — 状态机
    检测 pc_ready == 1
    ├─ pc_ready = 0             ← 消费标志
    └─ Chassis_MoveHoldYawStart(pc_vx, pc_vy, pc_circle)
    │
    ▼
chassis_task (5ms) — Chassis_ActionProcess()
    分段直行 + 航向检测 + 原地修正
    ↓
    Moto_Speed_Set_new() × 4 → ZDT_Chassis_SET
    Motor_Chassis_Send()      → USART2 DMA TX
    Moto_Chassis_Run()        → 同步启动
```

### 5.3 `pc_ready` 标志的生命周期

```
PC_Parse_Frame      pc_control_task       remote_task
────────────────    ────────────────      ───────────
pc_cmd_move_flag=1
                    读取 flag
                    写 pc_vx/pc_vy/
                       pc_circle
                    pc_ready = 1 ─────→   读取 pc_ready
                    清 pc_cmd_move_flag    pc_ready = 0
                                          Chassis_MoveHoldYawStart(...)
```

**注意**：`pc_cmd_move_flag` 归 `pc_control_task` 管理，`pc_ready` 归 `remote_task` 管理，互不冲突。

---

## 六、底盘运动控制

### 6.1 麦轮解算 (`Move_Transfrom`)

```
TargetA = Vx + Vy + Vw × (Car_H/2 + Car_W/2)
TargetB = -(Vx - Vy - Vw × (Car_H/2 + Car_W/2))
TargetC = -(Vx + Vy - Vw × (Car_H/2 + Car_W/2))
TargetD = Vx - Vy + Vw × (Car_H/2 + Car_W/2)

Car_H = 2.0 dm   (轴距)
Car_W = 1.83 dm  (轮距)
```

### 6.2 像素误差 → 轮圈数 (`PC_Calc_WheelCircles`)

```
距离(mm) = 像素 × PIXEL_TO_MM_SCALE
轮圈数   = 距离(mm) ÷ (π × WHEEL_DIAMETER_MM)

然后麦轮解算 (Vw=0):
  cA = Vx + Vy    cB = -Vx + Vy
  cC = -Vx - Vy   cD = Vx - Vy
```

### 6.3 底盘状态机 (`Chassis_ActionProcess`)

```
                    ┌─────────────┐
                    │ LINE_SEND   │ 发一小段直线位置命令
                    └──────┬──────┘
                           ↓
                    ┌─────────────┐
                    │ LINE_WAIT   │ 等最慢电机到位 (motor_down)
                    └──────┬──────┘
                           ↓
                ┌──────────────────────┐
                │ LINE_CHECK_YAW       │
                │ Yaw误差 > 死区?      │
                └───┬────────────┬─────┘
                    │ 否         │ 是
                    ↓            ↓
             LINE_SEND     TURN_SEND (原地修正)
                    ↑            ↓
                    │      TURN_WAIT
                    └────────────┘
                           │
                    CHASSIS_ACT_DONE
```

关键宏（[chassis_task.c](e:\HALproject\Logistics_AGV\Core\Src\chassis_task.c)）：

| 宏 | 默认值 | 含义 |
|----|--------|------|
| `CHASSIS_LINE_SEG_CIRCLE` | 0.5 | 直线每小段圈数 |
| `CHASSIS_YAW_DEADBAND_DEG` | 50.0° | 偏航死区 |
| `CHASSIS_TURN_FINISH_DEG` | 5.0° | 转向完成阈值 |
| `CHASSIS_TURN_FIXED_CIRCLE` | 0.08 | 每次转向修正圈数 |
| `CHASSIS_TURN_SPEED` | 10 | 转向速度 |

### 6.4 底盘动作接口

```c
// 保持当前航向直走 total_circle 圈，自动分段 + 偏航修正
void Chassis_MoveHoldYawStart(int32_t vx, int32_t vy, double total_circle);

// 转到指定绝对 Yaw 角（度）
void Chassis_TurnToYawStart(float target_yaw);

// 转到场坐标系相对角度（首次调用惰性捕获原点）
void Chassis_TurnRelativeStart(float delta_yaw);

// 查询状态
uint8_t Chassis_ActionBusy(void);   // 正在执行中
uint8_t Chassis_ActionDone(void);   // 刚完成（读取后清零）
```

### 6.5 电机反馈

- `motor_down`：选中的最慢电机到位标志（`chassis_task` 在 `Motor_Feedback_Poll()` 中置 1）
- `motor_in_pos`：电机位置到达标志
- `Motor_Read()`：找出四轮中 `abs(spd)` 最小且非零的电机，只让它回到位反馈（避免四轮同时回传造成串口拥堵）

---

## 七、标定参数速查

| 参数 | 文件 | 行 | 默认值 | 说明 |
|------|------|-----|--------|------|
| `WHEEL_DIAMETER_MM` | PC_rx.h | 44 | 65.0 | 轮子外径 mm |
| `PIXEL_TO_MM_SCALE` | PC_rx.h | 45 | 0.5 | 像素→mm 比例 |
| `VISION_MOVE_SPEED` | pc_control_task.c | 10 | 30 | Vision 微调固定速度 |
| `HSE_VALUE` | stm32f4xx_hal_conf.h | 99 | 8MHz | 晶振频率（必须实测！） |
| `CHASSIS_LINE_SEG_CIRCLE` | chassis_task.c | 44 | 0.5 | 直线每段圈数 |
| `CHASSIS_TURN_FIXED_CIRCLE` | chassis_task.c | 47 | 0.08 | 原地修正圈数 |
| `CHASSIS_TURN_SPEED` | chassis_task.c | 48 | 10 | 转向 Vw 速度 |
| `CHASSIS_TURN_DIR` | chassis_task.c | 49 | 1 | 转向方向（反了就改 -1） |
| `Car_H` | chassis_task.c | 52 | 2.0 | 轴距 (dm) |
| `Car_W` | chassis_task.c | 53 | 1.83 | 轮距 (dm) |

---

## 八、全局变量速查

### 遥控/上位机控制（`remote.h`）

```c
int32_t SetVx, SetVy, SetVw;       // 底盘速度
double  Set_Chassis_Circle;        // 底盘目标圈数
int32_t SetYawVx, SetPitVy;        // 云台速度
int32_t SetYawAcc, SetPitAcc;      // 云台加速度
double  Set_Yaw_Circle, Set_Pit_Circle;  // 云台目标圈数
int8_t  SetPlateAngle;             // 物料盘角度 (0-180)
int8_t  SetClipAngle;              // 夹爪角度 (0-100)
int8_t  SetYawAngle;               // Yaw 舵机角度 (0-100)
```

### 香橙派 Vision 控制（`PC_rx.h`）

```c
// 原始帧数据
int16_t  pc_cmd_dx, pc_cmd_dy;     // 像素误差
uint8_t  pc_cmd_move_flag;         // 有新帧（pc_control_task 消费）
uint8_t  pc_frame_color;           // 颜色 ID

// 换算后底盘控制（pc_control_task 写入，remote_task 消费）
int32_t  pc_vx, pc_vy, pc_vw;      // 底盘速度
double   pc_circle;                // 目标圈数
uint8_t  pc_ready;                 // 数据就绪标志（remote_task 消费后清零）

// 四轮独立圈数（PC_Calc_WheelCircles 输出）
double   pc_target_circle_A, B, C, D;

// 二维码
uint8_t  qr_put_order[3], qr_pick_order[3];
uint8_t  qr_received;
```

### IMU（`IMU_task.h`）

```c
float Roll, Pitch, Yaw;            // 实时姿态角
```

---

## 九、待完成项 (TODO)

| 项目 | 位置 | 说明 |
|------|------|------|
| 0x04 抓取动作 | PC_rx.c | 机械臂下爪 + 气爪闭合序列 |
| 0x05 释放动作 | PC_rx.c | 气爪打开序列 |
| 0x06 摄像头下降 | PC_rx.c | 升降机构控制 |
| 0xEA 叠料独立逻辑 | PC_rx.c | 与 `pc_parse_ctrl` 区分 |
| ACK 发送 | remote_task.c | 底盘静止判定 + `PC_Tx_Send` 回传 |
| UART5 初始化 | main.c | `HAL_UARTEx_ReceiveToIdle_DMA(&huart5, ...)` |
| HSE_VALUE 确认 | stm32f4xx_hal_conf.h | 核对 PCB 晶振实际频率 |
| `yaw_out` 声明 | remote_task.c 或 remote.h | 添加 extern 声明 |
