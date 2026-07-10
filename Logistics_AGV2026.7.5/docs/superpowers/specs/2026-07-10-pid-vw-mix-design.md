# 直线行走 PID Vw 混合修正设计

- **日期**: 2026-07-10
- **状态**: 设计完成
- **依赖**: [陀螺仪辅助底盘动作控制](2026-06-22-gyro-straight-line-design.md)、[场坐标系上电基准角](2026-06-25-field-reference-yaw-design.md)

---

## 1. 目标

用 PID 控制器在直线行走时根据 IMU 偏航误差混入 Vw 分量，取代"走一段→停下→查偏航→原地修正"模式。彻底去掉 LINE_CHECK_YAW 状态，所有偏差由 PID Vw 混合消化，大偏差仍兜底原地自转。

## 2. 状态机变化

**改前**（5 个活跃状态）：
```
LINE_SEND → LINE_WAIT → LINE_CHECK_YAW → LINE_SEND（循环）
                            ↓（偏差大）
                        TURN_SEND → TURN_WAIT → LINE_SEND
```

**改后**（4 个活跃状态，LINE_CHECK_YAW 删除）：
```
LINE_SEND → LINE_WAIT → LINE_SEND（循环）
    ↓（偏差超大）          ↑
TURN_SEND → TURN_WAIT ────┘
```

## 3. 各状态改动

### LINE_SEND（核心改动）
1. 计算 `yaw_err = Yaw - line_yaw_ref`
2. 若 `|yaw_err| > CHASSIS_YAW_FALLBACK_DEG` → 清 PID 积分，切 TURN_SEND 兜底
3. 否则 PID 算 Vw：`Vw = Kp*err + Ki*∫err + Kd*(err - last_err)`
4. Vw 限幅 ±CHASSIS_VW_MIX_MAX
5. `Chassis_SendPositionCmd(vx, vy, vw_mix, seg_circle)`
6. 扣减剩余圈数 → LINE_WAIT

### LINE_WAIT
`motor_down` 后直接回 `LINE_SEND`（不再去 LINE_CHECK_YAW）。

### LINE_CHECK_YAW
整个 case 及枚举值删除。

### TURN_WAIT
直线纠偏后回 LINE_SEND 时清零 PID 积分和上次误差。

## 4. PID 积分清零时机

| 时机 | 清零 |
|---|---|
| `Chassis_MoveHoldYawStart` | ✅ |
| LINE_SEND 触发兜底 TURN_SEND | ✅ |
| TURN_WAIT 纠偏完成回 LINE_SEND | ✅ |

## 5. 新增参数

| 宏 | 默认值 | 说明 |
|---|---|---|
| `CHASSIS_VW_MIX_KP` | 0.5 | P 增益：每 1° 偏航混入的 Vw |
| `CHASSIS_VW_MIX_KI` | 0.02 | I 增益：消除持续偏置 |
| `CHASSIS_VW_MIX_KD` | 0.1 | D 增益：抑制振荡 |
| `CHASSIS_VW_MIX_MAX` | 10 | Vw 混合上限 |
| `CHASSIS_YAW_FALLBACK_DEG` | 30.0 | 兜底阈值：超此值切原地自转 |

## 6. 新增 PID 状态字段

在 `ChassisAction` 结构体中新增：
- `float pid_integral` — 积分累加器
- `float pid_last_error` — 上一次误差（微分用）

## 7. 涉及文件

仅 `Core/Src/chassis_task.c`，不修改头文件。
