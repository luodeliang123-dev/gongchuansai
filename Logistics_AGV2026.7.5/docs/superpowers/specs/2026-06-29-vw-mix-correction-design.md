# 直线行走 Vw 混合修正设计

- **日期**: 2026-06-29
- **状态**: 设计中
- **依赖**: [场坐标系上电基准角](2026-06-25-field-reference-yaw-design.md)、[陀螺仪辅助底盘动作控制](2026-06-22-gyro-straight-line-design.md)

---

## 1. 问题

当前直线行走的航向修正方式是"停下 → 原地自转（TURN_SEND） → 继续走直线"。底盘走走停停，不够流畅。ZDT_X42S 位置模式电机会造成原地转向时的极限环振荡。

## 2. 目标

在直线命令中混入一个与偏航误差成比例的 Vw 分量，让底盘边直走边修正航向。小偏差用 Vw 混合消化，大偏差（超过兜底阈值）仍走原地自转兜底。

## 3. 方案

### 3.1 P 控制器

```
Vw = Kp × yaw_err
```

- `yaw_err`：当前 Yaw 与 `line_yaw_ref` 的偏差，范围 -180°~180°
- `Vw` 限制在 `±VW_MAX` 之间，防止急转弯
- 偏差绝对值 ≤ `YAW_DEADBAND_DEG` 时不修（死区）

### 3.2 状态流

```
LINE_SEND（Vw = Kp × 偏差，限幅 ±VW_MAX）
  → 偏差 > 兜底阈值 → TURN_SEND（原地自转兜底）
  → LINE_WAIT
  → LINE_CHECK_YAW
    → 偏差 > 兜底阈值 → TURN_SEND
    → 偏差 ≤ 兜底阈值 → LINE_SEND（继续混合修正）
```

原地自转（TURN_SEND/TURN_WAIT）保留不动，仅作为大偏差时的兜底手段。

### 3.3 改动范围

仅 `Core/Src/chassis_task.c`，改两处：

1. **LINE_SEND 状态**：算偏航误差 → 超兜底阈值切 TURN_SEND → 否则 Vw = Kp × 误差 → 混合到直线命令中
2. **LINE_CHECK_YAW 状态**：去掉死区判断，只判断兜底阈值。未超兜底直接回 LINE_SEND（Vw 混合已在 LINE_SEND 处理）

不改头文件，不新增对外接口。

### 3.4 新增参数

| 宏 | 建议默认值 | 作用 |
|---|---|---|
| `CHASSIS_VW_MIX_KP` | `0.5f` | P 增益，每 1° 偏差混入的 Vw |
| `CHASSIS_VW_MIX_MAX` | `10` | Vw 混合上限 |
| `CHASSIS_YAW_FALLBACK_DEG` | `30.0f` | 兜底阈值：超此值切回原地自转 |

### 3.5 不变的部分

| 模块 | 说明 |
|---|---|
| TURN_SEND / TURN_WAIT | 保留不动，大偏差兜底 |
| Chassis_MoveHoldYawStart | 不动 |
| Chassis_TurnRelativeStart | 不动 |
| remote_task.c | 不动 |

---

## 4. 涉及文件

| 文件 | 改动 |
|---|---|
| `Core/Src/chassis_task.c` | LINE_SEND 混合 Vw、LINE_CHECK_YAW 简化、新增 3 个参数宏 |
