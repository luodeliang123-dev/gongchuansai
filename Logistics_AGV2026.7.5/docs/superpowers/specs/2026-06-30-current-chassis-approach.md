# 当前底盘控制方案快照

- **日期**: 2026-06-30
- **用途**: 回退参考点。Vw 混合方案的上一版本。

---

## 1. 方案概述

直线行走采用"分段直线 → 到位 → 查偏航 → 原地自转修正"方式，**运动中不混入 Vw**。

## 2. 核心参数（Core/Src/chassis_task.c 第 44-51 行）

```c
#define CHASSIS_LINE_SEG_CIRCLE      0.1    /* 每段直线走多少圈 */
#define CHASSIS_YAW_DEADBAND_DEG     10.0f  /* 偏航死区：超此值进原地自转 */
#define CHASSIS_TURN_FINISH_DEG      5.0f   /* 转向完成阈值 */
#define CHASSIS_TURN_STEP_MAX_DEG    8.0f   /* 单次修正最大角度 */
#define CHASSIS_TURN_STEP_MIN_DEG    0.1f   /* 单次修正最小角度 */
#define CHASSIS_TURN_CIRCLE_PER_DEG  0.0126 /* 实测标定值 */
#define CHASSIS_TURN_SPEED           10     /* 转向速度 */
#define CHASSIS_TURN_DIR             1      /* 转向方向 */
```

## 3. 状态机流程

```
LINE_SEND (Vx, Vy, Vw=0) → LINE_WAIT (等 motor_down) → LINE_CHECK_YAW
  → |yaw_err| ≤ 10° → LINE_SEND (继续下一段)
  → |yaw_err| > 10° → TURN_SEND → TURN_WAIT → TURN_SEND → ... → LINE_SEND
  → line_remain_circle ≤ 0 → Chassis_ActionFinish()
```

## 4. 已知问题

- 直线走一段就偏航 > 10°，触发原地自转
- 原地自转过于敏感，到位后反复小角度摆动
- `Motor_Read()` 被注释掉（第 464 行），到位反馈依赖自动回传

## 5. 已保留的功能

- 场坐标系参考 Yaw（`chassis_reference_yaw` + 惰性捕获）
- `Chassis_TurnRelativeStart` 使用 `chassis_reference_yaw + delta_yaw`

## 6. 下一版计划

Vw 混合方案：LINE_SEND 中根据偏航偏差混入 Vw 分量，同时恢复 `Motor_Read()` 调用确保到位反馈正确。
