# 场坐标系上电基准角 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 chassis_task.c 中新增上电场参考角，所有转向以它为基准而非当前车头方向，消除直线偏航误差的累积。

**Architecture:** 仅改 `Core/Src/chassis_task.c` 一个文件。新增 `static float chassis_reference_yaw` 变量，上电时在 `chassic_task()` 主循环前捕获 IMU Yaw，`Chassis_TurnRelativeStart()` 中将 `Yaw + delta_yaw` 改为 `chassis_reference_yaw + delta_yaw`。不改头文件，不新增对外接口。

**Tech Stack:** STM32F4 + FreeRTOS + C (embedded, no test framework)

---

### Task 1: 新增场参考变量并上电捕获

**Files:**
- Modify: `Core/Src/chassis_task.c:99` (在 `chassis_action` 定义后)
- Modify: `Core/Src/chassis_task.c:204-206` (`chassic_task()` 主循环入口前)

- [ ] **Step 1: 新增 `chassis_reference_yaw` 静态变量**

在 `static ChassisAction chassis_action = {0};`（第 99 行）之后插入：

```c
static float chassis_reference_yaw = 0.0f;  /* 上电时锁定的场坐标系参考 Yaw，所有转向以此为基准 */
```

- [ ] **Step 2: 在 `chassic_task()` 主循环前捕获参考角**

在 `chassic_task()` 函数体内，`while (1)` 之前插入两行：

```c
void chassic_task(void *argument)
{
    osDelay(100);                     /* 等 IMU 稳定再读数 */
    chassis_reference_yaw = Yaw;      /* 上电锁定场坐标系原点 */

    while (1)
    {
        ...
```

> `osDelay(100)` 给 IMU_task 足够的启动时间（IMU_task 5ms 周期，100ms 足够读出稳定值）。如果 IMU 初始化时机有把握，也可缩短。

- [ ] **Step 3: 确认编译通过**

```bash
# 在 MDK-ARM 中 Rebuild，确认无编译错误
```

- [ ] **Step 4: 提交**

```bash
git add Core/Src/chassis_task.c
git commit -m "feat: add field reference yaw captured at power-on

Add chassis_reference_yaw static variable, captured once after
IMU stabilizes in chassic_task() main loop.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task 2: Chassis_TurnRelativeStart 改用场参考

**Files:**
- Modify: `Core/Src/chassis_task.c:182` (`Chassis_TurnRelativeStart()` 函数体内)

- [ ] **Step 1: 修改转向目标计算**

将 `Chassis_TurnRelativeStart()` 中的一行：

```c
// 改前
Chassis_TurnToYawStart(Chassis_YawNorm(Yaw + delta_yaw));

// 改后
Chassis_TurnToYawStart(Chassis_YawNorm(chassis_reference_yaw + delta_yaw));
```

具体位置：第 182 行。

- [ ] **Step 2: 确认编译通过**

```bash
# 在 MDK-ARM 中 Rebuild，确认无编译错误
```

- [ ] **Step 3: 提交**

```bash
git add Core/Src/chassis_task.c
git commit -m "feat: Chassis_TurnRelativeStart uses field reference yaw

Turn target is now chassis_reference_yaw + delta_yaw instead of
Yaw + delta_yaw. This prevents straight-line yaw drift from
accumulating into turn targets.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### 验证清单

改完后在实车上验证：

- [ ] 上电后，第一次 `Chassis_TurnRelativeStart(90)` 转到位后，Yaw 读数 ≈ `reference_yaw + 90`
- [ ] 先走一段直线（可能轻微偏航），再调 `Chassis_TurnRelativeStart(90)`，到位后 Yaw 读数仍然 ≈ `reference_yaw + 90`（误差不累积）
- [ ] 连续两次调 `Chassis_TurnRelativeStart(90)`：第一次转到 90°，第二次因已在 90° 场方向，几乎不动
- [ ] `Chassis_MoveHoldYawStart` 直线保持行为不变
