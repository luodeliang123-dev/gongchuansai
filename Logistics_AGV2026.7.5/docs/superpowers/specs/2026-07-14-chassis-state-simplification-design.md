# 底盘状态机简化设计

- 日期：2026-07-14
- 范围：`Core/Src/chassis_task.c`、`Core/Inc/chassis_task.h`，以及仅用于主机验证的测试文件

## 目标

在不改变底盘运动行为和公开动作函数的前提下，删除重复标志位，让一个状态枚举成为动作进度的唯一事实来源，并把电机到位反馈改成单次局部事件。

## 保持不变的行为与接口

- 保留 `Chassis_MoveHoldYawStart()`、`Chassis_TurnToYawStart()`、`Chassis_TurnRelativeStart()`、`Chassis_ActionStop()`、`Chassis_ActionBusy()` 和 `Chassis_ActionDone()`。
- 保留分段直行、PID 航向修正、偏航超过 30 度时原地纠偏、绝对转向和场地参考相对转向。
- 不修改 PID 参数、分段圈数、纠偏阈值、电机速度或四个电机的命令顺序。
- 保持动作完成状态，直到新动作启动或显式停止。
- `motor_down` 不再属于保留接口，将从头文件和实现中删除。

## 状态设计

使用一个 `ChassisActionState` 表达全部动作进度：

```text
IDLE
LINE_SEND -> LINE_WAIT -> LINE_SEND ... -> DONE
LINE_SEND -> RECOVER_SEND -> RECOVER_WAIT -> LINE_SEND
TURN_SEND -> TURN_WAIT -> TURN_SEND ... -> DONE
```

- `Chassis_ActionBusy()` 在 `LINE_*`、`RECOVER_*`、`TURN_*` 状态返回 1。
- `Chassis_ActionDone()` 仅在 `DONE` 状态返回 1。
- `Chassis_ActionStop()` 将任意状态切换为 `IDLE`。
- 独立转向使用 `TURN_*`；直线纠偏使用 `RECOVER_*`，因此不再需要 `after_turn`。
- 直线纠偏保持现有策略：每次只发送一个固定转向小段，到位后回到 `LINE_SEND`；如果偏航仍超过 30 度，下一次 `LINE_SEND` 会再次进入纠偏。
- 删除 `active`、`done` 和 `after_turn` 字段。

`ChassisAction` 仅保留运动所需数据：状态、直线速度、剩余圈数、直线参考航向、转向目标航向和 PID 积分/上次误差。

## 到位事件数据流

```text
Motor_Feedback_Poll()
  -> 读取 motor_fb_done 和 motor_in_pos
  -> 清除两个反馈变量
  -> 生成当前任务循环内的 position_reached
  -> Chassis_ActionProcess(position_reached)
```

`position_reached` 是一次性局部事件，不保存为新的全局标志。状态机仅在 `LINE_WAIT`、`RECOVER_WAIT` 和 `TURN_WAIT` 消费它。这样删除了 `motor_down`，同时保持 `Motor.c` 的现有反馈接口不变。

## 异常与边界处理

- 启动新动作时清除旧的 `motor_fb_done` 和 `motor_in_pos`，避免迟到反馈推进新动作。
- 发送状态收到的旧到位事件不推进状态。
- `total_circle <= 0` 时直接进入 `DONE`，不发送电机命令。
- 未知状态安全回退到 `IDLE`，不继续发送命令。
- 动作完成后普通 `Remote_Chassis_Route` 兼容路径仍可运行，与当前 `active == 0` 时的行为一致。

## 测试与验证

仓库当前没有 C 单元测试框架。本次使用 GCC 主机测试夹具包含真实的 `chassis_task.c`，仅桩替换 HAL、FreeRTOS、IMU 和电机外设依赖。测试按 TDD 顺序先失败、再实施最小重构，覆盖：

- 新直行动作的 Busy/Done 语义；
- 到位事件仅推进一次；
- 多段直行完成；
- 大偏航进入纠偏并返回直线；
- 独立转向完成；
- 显式停止进入 IDLE；
- 非法状态安全回退；
- `chassis_task.h` 不再公开 `motor_down`。

主机测试通过后，再构建 Keil 工程，检查 ARM 编译和链接结果。

## 非目标

- 不重构 `Motor.c` 或 `remote_task.c`。
- 不调整底盘控制参数或运动算法。
- 不引入新的全局完成标志、动作队列、超时机制或错误码。
