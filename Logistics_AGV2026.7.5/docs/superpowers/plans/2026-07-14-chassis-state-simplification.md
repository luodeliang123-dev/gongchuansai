# Chassis Remote Interface Simplification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (- [ ]) syntax for tracking.
>
> **User override:** Do not create or run tests. Do not compile or build. Do not stage or commit any file with Git.

**Goal:** Expose only Chassis_Move, Chassis_Turn, and Chassis_Done to remote while preserving motion behavior and adding a reliable power-on yaw zero.

**Architecture:** IMU_task records Yaw_Zero and imu_ready on the first successful sample. chassis_task keeps the accumulated logical target angle and uses explicit PREPARE states until IMU data is valid. Move and Turn always replace the current action; Turn accumulates its delta on the previous logical target.

**Tech Stack:** STM32F407, C99, FreeRTOS/CMSIS-RTOS2.

---

### Task 1: Record the power-on yaw zero

**Files:**
- Modify: Core/Inc/IMU_task.h
- Modify: Core/Src/IMU_task.c

- [ ] **Step 1: Add documented zero globals**

Add to IMU_task.h:

~~~c
extern float Yaw_Zero;       /* 上电后第一次有效 IMU 采样的 Yaw，定义逻辑 0 度 */
extern uint8_t imu_ready;    /* 第一次有效 IMU 采样完成：0=未完成，1=完成 */
~~~

Keep existing Roll, Pitch, Yaw declarations.

- [ ] **Step 2: Capture the first sample**

In IMU_task.c define:

~~~c
float Yaw_Zero = 0.0f;
uint8_t imu_ready = 0;
~~~

After IMU_read updates Roll, Pitch, and Yaw:

~~~c
if (!imu_ready)
{
    Yaw_Zero = Yaw;
    imu_ready = 1;
}
~~~

Do not overwrite Yaw_Zero on later samples.

### Task 2: Replace the chassis public API

**Files:**
- Modify: Core/Inc/chassis_task.h
- Modify: Core/Src/chassis_task.c

- [ ] **Step 1: Replace declarations with documented interfaces**

Keep Moto_Init for system startup and mark it as initialization-only. Replace the old action declarations with:

~~~c
/**
 * 启动或抢占直线动作。
 * vx/vy 是底盘平移速度，circle 是电机总圈数。
 * 函数非阻塞；新调用会立即覆盖当前直行或转向动作。
 * 直线航向锁定本次调用时的有效 Yaw。
 */
extern void Chassis_Move(int32_t vx, int32_t vy, double circle);

/**
 * 启动或抢占累计转向动作。
 * 上电时的陀螺仪方向定义为逻辑 0 度。
 * delta_yaw 累加到上一次目标角，连续两次 90 度目标为逻辑 180 度。
 * 函数非阻塞；新调用会立即覆盖当前动作，但不会清除累计目标角。
 */
extern void Chassis_Turn(float delta_yaw);

/**
 * 读取当前动作的完整结束事件。
 * 动作完成后的第一次调用返回 1，并清除本次完成事件。
 * remote 状态机应只在对应底盘移动状态中轮询此接口。
 */
extern uint8_t Chassis_Done(void);
~~~

Delete declarations for Chassis_MoveHoldYawStart, Chassis_TurnToYawStart, Chassis_TurnRelativeStart, Chassis_ActionStop, Chassis_ActionBusy, and Chassis_ActionDone. Do not expose chassic_task as a remote API.

- [ ] **Step 2: Add accumulated target and prepare states**

Include IMU_task.h already used by chassis_task.c. Add:

~~~c
static float target_relative_yaw = 0.0f;
~~~

Extend the internal state enum with:

~~~c
CHASSIS_ACT_LINE_PREPARE,
CHASSIS_ACT_TURN_PREPARE,
~~~

Retain LINE_SEND, LINE_WAIT, RECOVER_SEND, RECOVER_WAIT, TURN_SEND, TURN_WAIT, DONE.

- [ ] **Step 3: Implement Chassis_Move as an immediate replacement**

Rename the existing Chassis_MoveHoldYawStart function to Chassis_Move and use:

~~~c
void Chassis_Move(int32_t vx, int32_t vy, double total_circle)
{
    chassis_action.state = CHASSIS_ACT_LINE_PREPARE;
    chassis_action.line_vx = vx;
    chassis_action.line_vy = vy;
    chassis_action.line_remain_circle = total_circle;
    chassis_action.pid_integral = 0.0f;
    chassis_action.pid_last_error = 0.0f;
    motor_fb_done = 0;
    motor_in_pos = 0;
}
~~~

Do not modify target_relative_yaw. The current action is replaced immediately.

- [ ] **Step 4: Implement Chassis_Turn as an accumulated replacement**

Rename the old relative-turn entry to Chassis_Turn and use:

~~~c
void Chassis_Turn(float delta_yaw)
{
    target_relative_yaw =
        Chassis_YawNorm(target_relative_yaw + delta_yaw);
    chassis_action.state = CHASSIS_ACT_TURN_PREPARE;
    motor_fb_done = 0;
    motor_in_pos = 0;
}
~~~

Remove chassis_reference_yaw, chassis_ref_captured, Chassis_TurnToYawStart, and Chassis_TurnRelativeStart.

- [ ] **Step 5: Implement Chassis_Done**

Use:

~~~c
uint8_t Chassis_Done(void)
{
    if (chassis_action.state != CHASSIS_ACT_DONE)
        return 0;
    chassis_action.state = CHASSIS_ACT_IDLE;
    return 1;
}
~~~

Remove the public Busy, Stop, and old Done functions. The state machine still owns all internal stop and status transitions.

### Task 3: Add IMU preparation and preserve the state machine

**Files:**
- Modify: Core/Src/chassis_task.c

- [ ] **Step 1: Make task activity state-derived**

Treat every state except IDLE and DONE as active. The task loop must process an action when state is LINE_PREPARE, LINE_SEND, LINE_WAIT, RECOVER_SEND, RECOVER_WAIT, TURN_PREPARE, TURN_SEND, or TURN_WAIT.

- [ ] **Step 2: Prepare a line action**

Add:

~~~c
case CHASSIS_ACT_LINE_PREPARE:
    if (imu_ready)
    {
        chassis_action.line_yaw_ref = Yaw;
        chassis_action.turn_target_yaw = Yaw;
        chassis_action.state = CHASSIS_ACT_LINE_SEND;
    }
    break;
~~~

A zero or negative remaining circle is handled by LINE_SEND and transitions to DONE without sending a motor command.

- [ ] **Step 3: Prepare a turn action**

Add:

~~~c
case CHASSIS_ACT_TURN_PREPARE:
    if (imu_ready)
    {
        chassis_action.turn_target_yaw =
            Chassis_YawNorm(Yaw_Zero + target_relative_yaw);
        chassis_action.state = CHASSIS_ACT_TURN_SEND;
    }
    break;
~~~

This guarantees no turn command is sent before the first IMU sample establishes the power-on zero.

- [ ] **Step 4: Preserve correction and feedback behavior**

Keep PID constants, segment length, correction threshold, turn threshold, fixed turn circle, speed, direction, motor order, and local position_reached feedback handling unchanged. New commands clear motor_fb_done and motor_in_pos before replacing the state.

- [ ] **Step 5: Deliver Chassis_Done once**

Set DONE only when the complete action finishes. The first Chassis_Done call returns 1 and clears the state to IDLE, preventing later states from consuming the same event.

### Task 4: Update Remote call sites and comments

**Files:**
- Modify: Core/Src/remote_task.c
- Modify: Core/Src/chassis_task.c comments
- Modify: Core/Inc/chassis_task.h comments

- [ ] **Step 1: Rename the active Remote call**

Replace the active call:

~~~c
Chassis_MoveHoldYawStart(pc_vx, pc_vy, pc_circle);
~~~

with:

~~~c
Chassis_Move(pc_vx, pc_vy, pc_circle);
~~~

Update nearby comments to say that the three-interface action layer is non-blocking and supports replacement.

- [ ] **Step 2: Remove stale public API examples**

Update active documentation comments in the touched source/header files so they mention only Chassis_Move, Chassis_Turn, and Chassis_Done. Do not edit historical backup files.

### Task 5: Static review only

**Files:**
- Review: Core/Src/chassis_task.c
- Review: Core/Inc/chassis_task.h
- Review: Core/Src/IMU_task.c
- Review: Core/Inc/IMU_task.h
- Review: Core/Src/remote_task.c

- [ ] **Step 1: Inspect the final diff without staging**

Confirm only the intended production files changed. Do not run a compiler, test executable, firmware build, or Git staging command.

- [ ] **Step 2: Check API and behavior invariants by reading**

Confirm:

- Chassis_Move, Chassis_Turn, and Chassis_Done each have Chinese comments;
- old action API names are absent from active headers/source;
- Yaw_Zero is assigned once and imu_ready gates PREPARE states;
- every new Move/Turn immediately replaces the current state;
- target_relative_yaw survives Move/Turn preemption and accumulates Turn deltas;
- PID parameters, motor command order, segment values, and feedback flow are unchanged;
- no tests, builds, Git staging, or Git commits are performed.
