# 场坐标系上电基准角设计

- **日期**: 2026-06-25
- **状态**: 设计中
- **依赖**: [陀螺仪辅助底盘动作控制设计手册](../specs/2026-06-22-gyro-straight-line-design.md)

---

## 1. 问题

当前 `Chassis_TurnRelativeStart(90)` 的计算方式是 `Yaw + 90`——以**当前车头方向**为基准转 90°。如果调用前底盘因为直线行走已经偏航 5°，转向目标也会偏移 5°。误差会累积。

## 2. 目标

上电时记录一个 IMU 绝对角度作为**场坐标系原点**（`reference_yaw`）。此后所有转向都以这个原点为基准计算目标角度，不再依赖当前车头方向。这样每次转向都回到上电确定的绝对方向，直线段的偏航误差不会传递给后续转向。

## 3. 方案

只改 `Core/Src/chassis_task.c`，两处改动。

### 3.1 新增场参考变量

```c
static float chassis_reference_yaw = 0.0f;  /* 上电时锁定的场坐标系参考 Yaw，所有转向以此为基准 */
```

放在 `static ChassisAction chassis_action = {0};` 之后。

### 3.2 上电时捕获参考角

在 `chassic_task()` 主循环前：

```c
osDelay(100);                     /* 等 IMU 稳定 */
chassis_reference_yaw = Yaw;      /* 上电锁定场坐标系原点 */
```

不需要新增对外函数，不修改头文件。

### 3.3 Chassis_TurnRelativeStart 改用场参考

```c
// 改前
Chassis_TurnToYawStart(Chassis_YawNorm(Yaw + delta_yaw));

// 改后
Chassis_TurnToYawStart(Chassis_YawNorm(chassis_reference_yaw + delta_yaw));
```

## 4. 效果对比

### 改前：误差累积

```
reference_yaw = 42°（上电方向）
启动直线，Yaw=42° → 走歪到 47°
TurnRelativeStart(90) → 目标 = 47+90 = 137°
实际偏离上电方向 = 137-42 = 95°（多了 5° 误差）
```

### 改后：误差消除

```
reference_yaw = 42°（上电方向）
启动直线，Yaw=42° → 走歪到 47°
TurnRelativeStart(90) → 目标 = 42+90 = 132°
实际偏离上电方向 = 132-42 = 90°（精准）
```

## 5. 不变的部分

| 模块 | 影响 |
|---|---|
| `Chassis_MoveHoldYawStart` | 不改，继续锁定当前 Yaw 做直线保持（自参考闭环，不依赖坐标系） |
| `Chassis_TurnToYawStart` | 不改，继续接收 IMU 绝对角度 |
| `IMU_task` / `imu.c` | 不改 |
| `remote_task.c` | 不改，继续调 `Chassis_TurnRelativeStart(90)`，语义自动变为场坐标 |
| `chassis_task.h` | 不改 |

## 6. 涉及文件

| 文件 | 改动 |
|---|---|
| `Core/Src/chassis_task.c` | 新增 `chassis_reference_yaw` 变量，`chassic_task()` 中捕获参考角，`Chassis_TurnRelativeStart()` 改用场参考计算目标 |
