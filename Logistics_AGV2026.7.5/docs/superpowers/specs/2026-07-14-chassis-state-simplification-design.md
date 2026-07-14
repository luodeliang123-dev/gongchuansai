# 底盘 Remote 接口简化设计

- 日期：2026-07-14
- 范围：Core/Src/chassis_task.c、Core/Inc/chassis_task.h、Core/Src/IMU_task.c、Core/Inc/IMU_task.h、Core/Src/remote_task.c
- 用户约束：不创建或运行测试，不执行 Git 暂存或提交；接口必须有中文注释。

## 目标

Remote 只使用三个底盘控制接口，同时保留异步分段运动、PID 航向保持、原地纠偏和电机到位反馈。新命令可以立即抢占旧动作。

## Remote 公开接口

头文件保留以下三个控制接口，并写入完整注释：

~~~c
/**
 * 启动或抢占直线动作。
 * vx/vy 是底盘平移速度，circle 是电机总圈数。
 * 函数非阻塞；新调用会立即覆盖当前直行或转向动作。
 * 直线航向锁定本次调用时的有效 Yaw。
 */
void Chassis_Move(int32_t vx, int32_t vy, double circle);

/**
 * 启动或抢占累计转向动作。
 * 上电时的陀螺仪方向定义为逻辑 0 度。
 * delta_yaw 会累加到上一次目标角，例如连续两次 90 度目标为 180 度。
 * 函数非阻塞；新调用会立即覆盖当前动作，但不会清除累计目标角。
 */
void Chassis_Turn(float delta_yaw);

/**
 * 读取当前直行或转向动作的完整结束事件。
 * 动作完成后的第一次调用返回 1，并清除本次完成事件。
 * remote 状态机应只在对应底盘移动状态中轮询此接口。
 */
uint8_t Chassis_Done(void);
~~~

Moto_Init 继续保留给系统初始化使用，并在头文件中注明 remote 不得调用。旧的 Chassis_MoveHoldYawStart、Chassis_TurnToYawStart、Chassis_TurnRelativeStart、Chassis_ActionStop、Chassis_ActionBusy、Chassis_ActionDone 不再作为 Remote 接口。

## 上电零点与累计目标

IMU 第一次成功读取后保存：

~~~c
float Yaw_Zero;
uint8_t imu_ready;
~~~

底盘保存累计逻辑目标：

~~~c
static float target_relative_yaw;
~~~

Chassis_Turn(delta_yaw) 只更新累计逻辑目标：

~~~c
target_relative_yaw = Chassis_YawNorm(target_relative_yaw + delta_yaw);
~~~

真正发送转向前计算：

~~~c
turn_target_yaw = Chassis_YawNorm(Yaw_Zero + target_relative_yaw);
~~~

例如上电实际 Yaw 为 42 度：

- Chassis_Turn(90) 的实际目标为 132 度；
- 再次 Chassis_Turn(90) 的实际目标为 222 度；
- 即使第一次只到 130 度，第二次目标仍为 222 度，不累积测量误差。

## 状态机与抢占

状态枚举继续是动作状态唯一来源，并增加等待 IMU 的准备状态：

~~~text
IDLE
LINE_PREPARE -> LINE_SEND -> LINE_WAIT -> LINE_SEND ... -> DONE
TURN_PREPARE -> TURN_SEND -> TURN_WAIT -> TURN_SEND ... -> DONE
LINE_SEND -> RECOVER_SEND -> RECOVER_WAIT -> LINE_SEND
~~~

- Chassis_Move 总是覆盖当前上下文，保存新速度和圈数并进入 LINE_PREPARE。
- Chassis_Turn 总是覆盖当前上下文，累加目标角并进入 TURN_PREPARE。
- LINE_PREPARE、TURN_PREPARE 在 imu_ready 之前不发送命令。
- 新动作启动时清除 motor_fb_done 和 motor_in_pos。
- position_reached 仍是单循环局部事件，只在等待状态消费。
- Chassis_Done 在 DONE 状态首次读取时返回 1，并把状态清回 IDLE，防止后续状态重复切换。

## 航向与纠偏行为

- 直线动作在 LINE_PREPARE 进入 LINE_SEND 时锁定当前 Yaw。
- PID 参数、PID 混合上限、直线分段圈数、30 度纠偏阈值、5 度完成阈值、固定转向圈数、转向速度和电机顺序全部保持不变。
- 纠偏每次只发送一个固定转向小段，到位后回 LINE_SEND；若仍超过 30 度，下一次 LINE_SEND 再次纠偏。
- 新 Move 不清除累计转向目标角；新 Turn 继续在上一次目标角上累加。

## 边界处理

- IMU 未完成首次读取时，准备状态保持等待，不发送运动命令。
- 非法状态回到 IDLE，不发送命令。
- 新命令到达时旧动作立即失效，迟到反馈不会推进新动作。
- 公开接口均为非阻塞调用，注释明确说明调用和完成查询关系。

## 变更限制

- 只简化 Remote 可见接口，不改变底盘运动算法和电机协议。
- 不保留 motor_down、active、done、after_turn 等重复动作标志。
- 不执行测试、编译、构建、Git 暂存或 Git 提交。
