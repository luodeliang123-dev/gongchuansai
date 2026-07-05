# 陀螺仪辅助底盘动作控制设计手册

- **日期**: 2026-06-22
- **状态**: 已按当前代码实现更新
- **硬件**: STM32F4 + FreeRTOS + ZDT_X42S 第二代闭环步进电机
- **IMU**: JY901 类 IMU，I2C，`IMU_task` 每 5ms 更新全局变量 `Yaw`
- **底盘**: 四麦克纳姆轮，`Move_Transfrom(Vx, Vy, Vw)` 完成底盘速度到四轮速度的解算

---

## 1. 设计目标

底盘在直线行走时，因为四轮机械差异、地面摩擦、重心偏移等原因，会逐渐偏航。项目需要利用 IMU 的 `Yaw` 角，让底盘在位置模式电机约束下尽量保持方向。

同时，路线中不只有直线，还会出现 90 度转向。因此本方案不只解决“直行纠偏”，而是提供两个简单动作：

```c
Chassis_MoveHoldYawStart(vx, vy, total_circle);  // 保持当前航向直走
Chassis_TurnRelativeStart(delta_yaw);            // 相对当前角度原地转向
```

上层 `remote_task` 只负责启动动作和等待完成，底盘动作细节由 `chassis_task` 处理。

---

## 2. 电机约束

ZDT_X42S 当前使用的是**位置模式**：

- 每次命令表示“从当前位置相对运动 N 圈”
- 命令发出后电机自己运行，到位后回传 `[ID] FD 9F 6B`
- 不适合像速度模式那样每 5ms 连续刷新目标
- 如果连续刷新相对位置目标，会导致目标不断前移，电机可能一直到不了位

因此本方案不采用连续流式 PID，而采用：

```text
发一小段位置命令
等待到位
读取 Yaw
必要时原地修正
再发下一小段
```

---

## 3. 总体方案

### 3.1 直线动作

直线动作不是一次发完整距离，而是把总圈数拆成多段。

例如：

```c
Chassis_MoveHoldYawStart(20, 0, 20.0);
```

含义是：

```text
以 Vx=20, Vy=0 的方向，保持当前 Yaw，累计直线走 20 圈
```

如果 `CHASSIS_LINE_SEG_CIRCLE = 0.10`，实际执行过程是：

```text
锁定当前 Yaw 作为目标航向
发 0.10 圈直线
等电机到位
检查当前 Yaw
偏差小：继续发下一段
偏差大：原地转回目标 Yaw，再继续发下一段
直到累计发完 20 圈直线
```

注意：中间用于修正航向的原地转向圈数不计入这 20 圈。20 圈只表示直线段累计圈数。

### 3.2 转向动作

例如：

```c
Chassis_TurnRelativeStart(90.0f);
```

含义是：

```text
以当前 Yaw 为基准，原地转 90 度
```

实际执行过程：

```text
target_yaw = 当前 Yaw + 90
计算 target_yaw - 当前 Yaw 的误差
按误差大小发一小段原地转向命令
等电机到位
再读 Yaw
继续逼近目标角度
直到误差小于完成阈值
```

---

## 4. 状态机

状态机定义在 `Core/Src/chassis_task.c`：

```c
typedef enum
{
    CHASSIS_ACT_IDLE = 0,
    CHASSIS_ACT_LINE_SEND,
    CHASSIS_ACT_LINE_WAIT,
    CHASSIS_ACT_LINE_CHECK_YAW,
    CHASSIS_ACT_TURN_SEND,
    CHASSIS_ACT_TURN_WAIT,
    CHASSIS_ACT_DONE
} ChassisActionState;
```

状态含义：

| 状态 | 含义 |
|---|---|
| `CHASSIS_ACT_IDLE` | 空闲，没有动作 |
| `CHASSIS_ACT_LINE_SEND` | 发送一小段直线位置命令 |
| `CHASSIS_ACT_LINE_WAIT` | 等这一小段直线到位 |
| `CHASSIS_ACT_LINE_CHECK_YAW` | 直线段结束后检查 Yaw 是否偏航 |
| `CHASSIS_ACT_TURN_SEND` | 发送一小段原地转向命令 |
| `CHASSIS_ACT_TURN_WAIT` | 等这一小段转向到位 |
| `CHASSIS_ACT_DONE` | 动作完成 |

---

## 5. 关键数据

`chassis_task.c` 中的动作上下文：

```c
typedef struct
{
    uint8_t active;
    uint8_t done;
    ChassisActionState state;
    ChassisAfterTurn after_turn;

    int32_t line_vx;
    int32_t line_vy;
    double line_remain_circle;
    float line_yaw_ref;

    float turn_target_yaw;
} ChassisAction;
```

重要字段：

| 字段 | 说明 |
|---|---|
| `active` | 当前是否有底盘动作正在执行 |
| `done` | 动作是否完成，给 `remote_task` 查询 |
| `line_vx`, `line_vy` | 直线动作速度 |
| `line_remain_circle` | 直线动作剩余圈数 |
| `line_yaw_ref` | 直线开始时锁定的目标航向 |
| `turn_target_yaw` | 当前转向目标角 |
| `after_turn` | 转向完成后是结束，还是回到直线动作 |

---

## 6. 直线保持航向逻辑

### 6.1 启动动作

接口：

```c
void Chassis_MoveHoldYawStart(int32_t vx, int32_t vy, double total_circle);
```

启动时保存：

```c
chassis_action.line_vx = vx;
chassis_action.line_vy = vy;
chassis_action.line_remain_circle = total_circle;
chassis_action.line_yaw_ref = Yaw;
```

`line_yaw_ref` 是直线动作开始瞬间的 IMU 航向。后续所有直线段都以它为参考。

### 6.2 分段发送

核心逻辑：

```c
seg_circle = chassis_action.line_remain_circle;
if (seg_circle > CHASSIS_LINE_SEG_CIRCLE)
{
    seg_circle = CHASSIS_LINE_SEG_CIRCLE;
}

Chassis_SendPositionCmd(chassis_action.line_vx,
                        chassis_action.line_vy,
                        0,
                        seg_circle);

chassis_action.line_remain_circle -= seg_circle;
```

这里保证：

```text
累计发出的直线圈数 = 用户要求的 total_circle
```

如果要求走 20 圈，每段 0.10 圈，代码会累计发送约 200 个相对位置小命令，而不是覆盖最开始的 20 圈大命令。

### 6.3 航向误差计算

函数：

```c
static float Chassis_YawError(float target, float current)
{
    float err = target - current;
    while (err > 180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
    return err;
}
```

作用：

```text
把角度误差归一化到 -180~180
```

这样可以避免 0 度和 360 度附近的跳变。

例子：

```text
target = 358
current = 2
普通相减 = 356
归一化后 = -4
```

实际只需要往负方向转 4 度。

### 6.4 是否需要修正

每段直线到位后：

```c
float yaw_err = Chassis_YawError(chassis_action.line_yaw_ref, Yaw);

if (Chassis_AbsF(yaw_err) > CHASSIS_YAW_DEADBAND_DEG)
{
    chassis_action.turn_target_yaw = chassis_action.line_yaw_ref;
    chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;
    chassis_action.state = CHASSIS_ACT_TURN_SEND;
}
else
{
    chassis_action.state = CHASSIS_ACT_LINE_SEND;
}
```

逻辑：

```text
偏航小于死区：不修正，继续下一段直线
偏航大于死区：原地转回 line_yaw_ref，然后继续下一段直线
```

---

## 7. 原地转向逻辑

### 7.1 转到指定角度

接口：

```c
void Chassis_TurnToYawStart(float target_yaw);
```

它用于转到一个绝对 Yaw 角。

### 7.2 相对当前角度转向

接口：

```c
void Chassis_TurnRelativeStart(float delta_yaw);
```

例如：

```c
Chassis_TurnRelativeStart(90.0f);
```

表示从当前方向开始，转 90 度。

### 7.3 每次只转一小段

转向时计算：

```c
yaw_err = Chassis_YawError(chassis_action.turn_target_yaw, Yaw);
abs_err = Chassis_AbsF(yaw_err);
```

如果误差已经小于完成阈值：

```c
if (abs_err <= CHASSIS_TURN_FINISH_DEG)
```

就认为转向完成。

否则计算本次转多少度：

```c
step_deg = Chassis_ClampF(abs_err,
                          CHASSIS_TURN_STEP_MIN_DEG,
                          CHASSIS_TURN_STEP_MAX_DEG);
circle = step_deg * CHASSIS_TURN_CIRCLE_PER_DEG;
```

然后根据误差正负决定 `Vw` 方向：

```c
vw = (yaw_err > 0.0f) ? CHASSIS_TURN_SPEED : -CHASSIS_TURN_SPEED;
vw *= CHASSIS_TURN_DIR;
```

最后发原地转向命令：

```c
Chassis_SendPositionCmd(0, 0, vw, circle);
```

---

## 8. 电机命令发送

统一由 `Chassis_SendPositionCmd()` 发送：

```c
static void Chassis_SendPositionCmd(int32_t vx, int32_t vy, int32_t vw, double circle)
{
    Move_Transfrom(vx, vy, vw);

    motor_down = 0;
    motor_in_pos = 0;

    Moto_SpeedSet(-TargetA, -TargetB, -TargetC, -TargetD, circle, ZDT_Chassis_SET);
    Motor_Read(-TargetA, -TargetB, -TargetC, -TargetD, circle);

    Motor_Chassis_Send(ZDT_Chassis_SET, ZDT_Chassis_BUFF_SIZE);
    osDelay(5);
    Moto_Chassis_Run();
}
```

流程：

```text
1. Move_Transfrom() 解算四轮速度
2. Moto_SpeedSet() 写入速度和本段圈数
3. Motor_Read() 只开启一个电机的到位反馈
4. Motor_Chassis_Send() 发送位置参数
5. Moto_Chassis_Run() 同步启动电机
```

---

## 9. 到位反馈策略

本方案不等待四个电机全部回传。

原因：

```text
四个电机同时回传容易造成串口拥堵，甚至状态锁死
```

因此每段命令只开启一个电机的到位反馈。

选择策略在 `Motor_Read()`：

```c
spd_abs[0] = abs(spd1);
spd_abs[1] = abs(spd2);
spd_abs[2] = abs(spd3);
spd_abs[3] = abs(spd4);

for (i = 0; i < 4; i++)
{
    if (spd_abs[i] > 0 && spd_abs[i] < min_spd)
    {
        min_spd = spd_abs[i];
        slow_id = i + 1;
    }
}

Moto_DownAsk(slow_id, ZDT_Chassis_SET);
```

逻辑：

```text
同样走 circle 圈，速度越小，耗时越长
所以选择速度绝对值最小且不为 0 的电机
等这个电机到位，其他速度更快的电机理论上也应该到位
```

---

## 10. 主要参数

参数位于 `Core/Src/chassis_task.c` 顶部。

```c
#define CHASSIS_LINE_SEG_CIRCLE      0.10
#define CHASSIS_YAW_DEADBAND_DEG     1.5f
#define CHASSIS_TURN_FINISH_DEG      1.0f
#define CHASSIS_TURN_STEP_MAX_DEG    8.0f
#define CHASSIS_TURN_STEP_MIN_DEG    1.0f
#define CHASSIS_TURN_CIRCLE_PER_DEG  0.0083
#define CHASSIS_TURN_SPEED           20
#define CHASSIS_TURN_DIR             1
```

| 参数 | 作用 | 调大效果 | 调小效果 |
|---|---|---|---|
| `CHASSIS_LINE_SEG_CIRCLE` | 每段直线走多少圈 | 更顺，修正频率低 | 更准，停顿更明显 |
| `CHASSIS_YAW_DEADBAND_DEG` | 直线偏航死区 | 少修正，不敏感 | 修正更频繁 |
| `CHASSIS_TURN_FINISH_DEG` | 转向完成误差 | 更容易完成 | 转得更准但可能反复修 |
| `CHASSIS_TURN_STEP_MAX_DEG` | 单次最大修正角度 | 转向快，可能过冲 | 转向稳，但慢 |
| `CHASSIS_TURN_STEP_MIN_DEG` | 单次最小修正角度 | 小误差也能动 | 小误差更细 |
| `CHASSIS_TURN_CIRCLE_PER_DEG` | 转 1 度需要的电机圈数 | 同样角度转得更多 | 同样角度转得更少 |
| `CHASSIS_TURN_SPEED` | 原地转向速度 | 转得快，可能过冲 | 转得慢，更稳 |
| `CHASSIS_TURN_DIR` | 转向方向修正 | `1` 或 `-1` | 方向反了就改符号 |

---

## 11. 转向标定方法

`CHASSIS_TURN_CIRCLE_PER_DEG` 必须实测。

建议步骤：

1. 先让底盘原地转一小段，例如电机转 `0.10` 圈。
2. 读取 IMU 的 Yaw 变化量，例如实际变化 `12 度`。
3. 计算：

```text
CHASSIS_TURN_CIRCLE_PER_DEG = 0.10 / 12 = 0.0083
```

如果调用：

```c
Chassis_TurnRelativeStart(90.0f);
```

实际往反方向转，则修改：

```c
#define CHASSIS_TURN_DIR -1
```

---

## 12. 上层路线接入

`remote_task.c` 中，`START_TO_QRCode` 已改成：

```c
#define START_TO_QRCODE_CIRCLE  1.20

static uint8_t start_to_qrcode_started = 0;

case START_TO_QRCode:
{
    Remote_Clip(Clip_Angle_Close);
    Remote_Plate(Plate_Angle_3);
    Remote_Yaw_Route(10, 10, yaw_out);
    Remote_Pit_Route(0, 0, 0);

    if (start_to_qrcode_started == 0)
    {
        Chassis_MoveHoldYawStart(20, 0, START_TO_QRCODE_CIRCLE);
        start_to_qrcode_started = 1;
    }

    if (Chassis_ActionDone())
    {
        sport_remote = Scan_QRCode;
        start_to_qrcode_started = 0;
        motor_down = 0;
    }
}
break;
```

上层任务要注意：

- 动作只启动一次，不能在 10ms 循环里反复调用启动函数
- 用 `Chassis_ActionDone()` 判断动作完成
- 每个路线状态如果要启动底盘动作，建议都加一个 `started` 标志

---

## 13. 调车建议

### 13.1 直线偏航大

可以尝试：

```c
CHASSIS_LINE_SEG_CIRCLE 从 0.10 改为 0.05
CHASSIS_YAW_DEADBAND_DEG 从 1.5 改为 1.0
```

代价是停顿感更明显。

### 13.2 走一下停一下太明显

可以尝试：

```c
CHASSIS_LINE_SEG_CIRCLE 从 0.10 改为 0.20
```

代价是每段之间偏航可能积累更多。

### 13.3 转向过头

可以尝试：

```c
CHASSIS_TURN_SPEED 降低
CHASSIS_TURN_STEP_MAX_DEG 降低
CHASSIS_TURN_CIRCLE_PER_DEG 略微降低
```

### 13.4 转向不到位

可以尝试：

```c
CHASSIS_TURN_CIRCLE_PER_DEG 略微增大
CHASSIS_TURN_FINISH_DEG 略微减小
```

### 13.5 转向方向反了

修改：

```c
#define CHASSIS_TURN_DIR -1
```

---

## 14. 代码执行思路

### 14.1 上层路线只启动动作

`remote_task.c` 不直接连续发底盘命令，而是只做两件事：

```text
1. 第一次进入某个路线状态时，调用底盘动作启动函数
2. 后续循环里只查询 Chassis_ActionDone()
```

例如 `START_TO_QRCode`：

```c
if (start_to_qrcode_started == 0)
{
    Chassis_MoveHoldYawStart(20, 0, START_TO_QRCODE_CIRCLE);
    start_to_qrcode_started = 1;
}

if (Chassis_ActionDone())
{
    sport_remote = Scan_QRCode;
    start_to_qrcode_started = 0;
    motor_down = 0;
}
```

这里 `start_to_qrcode_started` 的作用是防止 `remote_task` 每 10ms 重复启动同一个底盘动作。

### 14.2 chassis_task 负责动作推进

`chassic_task()` 每 5ms 运行一次，先轮询电机反馈：

```c
Motor_Feedback_Poll();
```

如果收到被选中电机的到位反馈，就置位：

```c
motor_down = 1;
```

然后如果当前有底盘动作在执行：

```c
if (chassis_action.active)
{
    Chassis_ActionProcess();
    osDelay(5);
    continue;
}
```

也就是说，真正的分段直线、等待到位、Yaw 检查、原地修正都在 `Chassis_ActionProcess()` 里推进。

### 14.3 普通底盘命令仍然兼容

如果没有动作层任务在执行，代码仍然兼容原来的：

```c
Remote_Chassis_Route(Vx, Vy, Vw, Circle);
```

只有当 `SetVx/SetVy/SetVw/Set_Chassis_Circle` 变化时才发一次位置命令。

---

## 15. 标志位和状态转换

### 15.1 标志位定义

| 标志位 | 所在文件 | 含义 | 谁置位 | 谁清零 |
|---|---|---|---|---|
| `start_to_qrcode_started` | `remote_task.c` | 某个路线状态里的动作启动标志，防止重复启动 | `remote_task` 第一次启动动作后置 1 | 动作完成切换状态时清 0 |
| `chassis_action.active` | `chassis_task.c` | 底盘动作运行标志，1 表示动作层正在接管底盘 | `Chassis_MoveHoldYawStart()` 或 `Chassis_TurnToYawStart()` | `Chassis_ActionFinish()` 或 `Chassis_ActionStop()` |
| `chassis_action.done` | `chassis_task.c` | 底盘动作完成标志，给上层查询 | `Chassis_ActionFinish()` | 启动新动作时清 0 |
| `chassis_action.state` | `chassis_task.c` | 当前动作状态机状态 | 启动函数和 `Chassis_ActionProcess()` | 不单独清零，随状态机切换 |
| `chassis_action.after_turn` | `chassis_task.c` | 转向结束后的去向 | 启动函数或直线偏航检查 | 下一次转向任务重新设置 |
| `motor_down` | `chassis_task.c` | 当前小段电机已到位标志 | `chassic_task()` 收到电机到位反馈后置 1 | 状态机处理到位事件后清 0 |
| `motor_in_pos` | `Motor.c` | 电机反馈解析出的原始到位标志 | `Motor_Feedback_Parse()` | `chassic_task()` 读取后清 0 |

### 15.2 直线动作状态转换

调用：

```c
Chassis_MoveHoldYawStart(vx, vy, total_circle);
```

启动时设置：

```c
chassis_action.active = 1;
chassis_action.done = 0;
chassis_action.state = CHASSIS_ACT_LINE_SEND;
chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;
chassis_action.line_remain_circle = total_circle;
chassis_action.line_yaw_ref = Yaw;
```

状态转换：

```text
CHASSIS_ACT_LINE_SEND
    发送一小段直线命令
    line_remain_circle -= seg_circle
    -> CHASSIS_ACT_LINE_WAIT

CHASSIS_ACT_LINE_WAIT
    等 motor_down == 1
    清 motor_down
    -> CHASSIS_ACT_LINE_CHECK_YAW

CHASSIS_ACT_LINE_CHECK_YAW
    计算 yaw_err = line_yaw_ref - 当前 Yaw
    如果 abs(yaw_err) <= CHASSIS_YAW_DEADBAND_DEG
        -> CHASSIS_ACT_LINE_SEND
    如果 abs(yaw_err) > CHASSIS_YAW_DEADBAND_DEG
        turn_target_yaw = line_yaw_ref
        after_turn = CHASSIS_AFTER_TURN_LINE_SEND
        -> CHASSIS_ACT_TURN_SEND

CHASSIS_ACT_TURN_SEND / CHASSIS_ACT_TURN_WAIT
    原地转回 line_yaw_ref
    转完后因为 after_turn 是 CHASSIS_AFTER_TURN_LINE_SEND
        -> CHASSIS_ACT_LINE_SEND

line_remain_circle <= 0
    Chassis_ActionFinish()
    active = 0
    done = 1
    state = CHASSIS_ACT_DONE
```

### 15.3 独立转向状态转换

调用：

```c
Chassis_TurnRelativeStart(90.0f);
```

内部会转成：

```c
Chassis_TurnToYawStart(当前 Yaw + 90);
```

启动时设置：

```c
chassis_action.active = 1;
chassis_action.done = 0;
chassis_action.state = CHASSIS_ACT_TURN_SEND;
chassis_action.after_turn = CHASSIS_AFTER_TURN_DONE;
chassis_action.turn_target_yaw = target_yaw;
```

状态转换：

```text
CHASSIS_ACT_TURN_SEND
    计算 yaw_err = turn_target_yaw - 当前 Yaw
    如果 abs(yaw_err) <= CHASSIS_TURN_FINISH_DEG
        因为 after_turn 是 CHASSIS_AFTER_TURN_DONE
        Chassis_ActionFinish()
        active = 0
        done = 1
        -> CHASSIS_ACT_DONE
    如果 abs(yaw_err) > CHASSIS_TURN_FINISH_DEG
        根据误差计算 step_deg 和 circle
        发送一小段原地转向命令
        -> CHASSIS_ACT_TURN_WAIT

CHASSIS_ACT_TURN_WAIT
    等 motor_down == 1
    清 motor_down
    -> CHASSIS_ACT_TURN_SEND
```

### 15.4 到位反馈标志转换

本方案只开启一个预计最慢电机的到位反馈。

转换关系：

```text
Motor_Feedback_Parse()
    收到 [ID] FD 9F 6B
    motor_in_pos = 1

chassic_task()
    看到 motor_fb_done == 1
    如果 motor_in_pos == 1
        motor_down = 1
        motor_in_pos = 0
    motor_fb_done = 0

Chassis_ActionProcess()
    LINE_WAIT 或 TURN_WAIT 看到 motor_down == 1
        motor_down = 0
        进入下一状态
```

`motor_in_pos` 是电机反馈解析层的原始标志。`motor_down` 是底盘动作层使用的“本段完成”标志。

---

## 16. 调参方法

建议按下面顺序调，不要一开始同时改多个参数。

### 16.1 先标定转向比例

先调：

```c
#define CHASSIS_TURN_CIRCLE_PER_DEG  0.0083
```

方法：

```text
1. 让底盘原地转一个固定小圈数，例如 0.10 圈
2. 记录 IMU Yaw 实际变化，例如 12 度
3. CHASSIS_TURN_CIRCLE_PER_DEG = 0.10 / 12 = 0.0083
```

如果转向方向反了，只改：

```c
#define CHASSIS_TURN_DIR -1
```

### 16.2 再调转向是否过冲

如果转向过头：

```text
优先降低 CHASSIS_TURN_STEP_MAX_DEG
其次降低 CHASSIS_TURN_SPEED
最后微调降低 CHASSIS_TURN_CIRCLE_PER_DEG
```

如果转向太慢：

```text
先增大 CHASSIS_TURN_STEP_MAX_DEG
再适当增大 CHASSIS_TURN_SPEED
```

### 16.3 再调直线分段长度

如果直线走得不够直：

```text
减小 CHASSIS_LINE_SEG_CIRCLE
例如 0.10 -> 0.05
```

如果走一下停一下太明显：

```text
增大 CHASSIS_LINE_SEG_CIRCLE
例如 0.10 -> 0.20
```

### 16.4 最后调偏航死区

如果频繁小幅修正：

```text
增大 CHASSIS_YAW_DEADBAND_DEG
例如 1.5 -> 2.0
```

如果允许偏太多才修：

```text
减小 CHASSIS_YAW_DEADBAND_DEG
例如 1.5 -> 1.0
```

调参原则：

```text
先让转向方向和角度大致正确
再调直线分段
最后调死区
```

---

## 17. 当前方案边界

当前方案能保证：

```text
电机侧累计发送的直线圈数等于 total_circle
```

但不能保证：

```text
车体在地面上的真实位移严格等于 total_circle * 轮周长
```

原因是麦克纳姆轮存在侧滑、地面摩擦变化、轮径误差等实际因素。若后续需要更高精度位置控制，需要增加编码器里程计融合、二维码定位、视觉定位或外部定位。

---

## 18. 涉及文件

| 文件 | 作用 |
|---|---|
| `Core/Src/chassis_task.c` | 底盘动作状态机、分段直线、Yaw 修正、原地转向 |
| `Core/Inc/chassis_task.h` | 对外暴露底盘动作接口 |
| `Core/Src/remote_task.c` | 路线状态机中启动底盘动作并等待完成 |
| `Core/Src/Motor.c` | 电机位置命令、到位反馈解析 |
| `Core/Inc/Motor.h` | 电机相关接口声明 |
