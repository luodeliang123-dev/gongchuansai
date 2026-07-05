# 直线行走 Vw 混合修正 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在直线命令中混入与偏航误差成比例的 Vw 分量，让底盘边直走边修正航向，大偏差仍兜底原地自转。

**Architecture:** 仅改 `Core/Src/chassis_task.c`。LINE_SEND 状态中增加 P 控制器计算 Vw = Kp × yaw_err，混入 Chassis_SendPositionCmd。LINE_CHECK_YAW 简化为只判断兜底阈值。TURN_SEND/TURN_WAIT 保留不动。

**Tech Stack:** STM32F4 + FreeRTOS + C (embedded, no test framework)

---

### Task 1: 新增 Vw 混合参数宏

**Files:**
- Modify: `Core/Src/chassis_task.c:38`（CHASSIS_TURN_DIR 之后）

- [ ] **Step 1: 在文件顶部参数区新增三个宏**

在 `#define CHASSIS_TURN_DIR  1`（第 38 行）之后插入：

```c
#define CHASSIS_VW_MIX_KP            0.5f   /* Vw 混合 P 增益：每 1° 偏航偏差混入的 Vw 量 */
#define CHASSIS_VW_MIX_MAX           10     /* Vw 混合上限：防止急转弯 */
#define CHASSIS_YAW_FALLBACK_DEG     30.0f  /* 兜底阈值：偏航偏差超过此值切回原地自转修正 */
```

- [ ] **Step 2: 确认编译通过**

在 MDK-ARM 中 Rebuild，确认无编译错误。

- [ ] **Step 3: 提交**

```bash
git add Core/Src/chassis_task.c
git commit -m "feat: add Vw mix correction parameters

Add CHASSIS_VW_MIX_KP, CHASSIS_VW_MIX_MAX, and
CHASSIS_YAW_FALLBACK_DEG macros for P-controller yaw
correction during straight-line movement.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task 2: 修改 LINE_SEND 状态混入 Vw

**Files:**
- Modify: `Core/Src/chassis_task.c:293-321`（LINE_SEND case）

- [ ] **Step 1: 将 LINE_SEND 状态从纯直线改为混合 Vw**

将第 293~321 行的 `case CHASSIS_ACT_LINE_SEND:` 整段替换为：

```c
		case CHASSIS_ACT_LINE_SEND:
		{
			double seg_circle;
			float yaw_err;
			int32_t vw_mix;

			if (chassis_action.line_remain_circle <= 0.0001)
			{
				Chassis_ActionFinish();
				break;
			}

			/* 计算当前偏航偏差：锁定航向 vs 当前 IMU 航向 */
			yaw_err = Chassis_YawError(chassis_action.line_yaw_ref, Yaw);

			/* 偏差超过兜底阈值，切回原地自转修正（TURN_SEND） */
			if (Chassis_AbsF(yaw_err) > CHASSIS_YAW_FALLBACK_DEG)
			{
				chassis_action.turn_target_yaw = chassis_action.line_yaw_ref;
				chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;
				chassis_action.state = CHASSIS_ACT_TURN_SEND;
				break;
			}

			/*
			 * P 控制器：Vw = Kp × 偏差，夹在 ±VW_MAX 之间。
			 * 正偏差 → Vw 正 → 底盘顺时针修正；负偏差反之。
			 * 偏差在死区内时 Vw 接近 0，自然不修。
			 */
			vw_mix = (int32_t)(CHASSIS_VW_MIX_KP * yaw_err);
			if (vw_mix > CHASSIS_VW_MIX_MAX)        vw_mix = CHASSIS_VW_MIX_MAX;
			else if (vw_mix < -CHASSIS_VW_MIX_MAX)  vw_mix = -CHASSIS_VW_MIX_MAX;

			/* 本次直线最多只走 CHASSIS_LINE_SEG_CIRCLE，最后一段不足就走剩余值 */
			seg_circle = chassis_action.line_remain_circle;
			if (seg_circle > CHASSIS_LINE_SEG_CIRCLE)
			{
				seg_circle = CHASSIS_LINE_SEG_CIRCLE;
			}

			/* 直线段混入 Vw 分量：边直走边修正航向 */
			Chassis_SendPositionCmd(chassis_action.line_vx, chassis_action.line_vy, vw_mix, seg_circle);

			/* 已经发出去的直线圈数从剩余量里扣掉，保证累计发出的直线段等于总目标 */
			chassis_action.line_remain_circle -= seg_circle;
			chassis_action.state = CHASSIS_ACT_LINE_WAIT;
			break;
		}
```

- [ ] **Step 2: 确认编译通过**

在 MDK-ARM 中 Rebuild，确认无编译错误。

- [ ] **Step 3: 提交**

```bash
git add Core/Src/chassis_task.c
git commit -m "feat: mix Vw into straight-line command for yaw correction

P-controller computes Vw = Kp * yaw_err, clamped to ±VW_MAX.
Falls back to TURN_SEND if error exceeds fallback threshold.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task 3: 简化 LINE_CHECK_YAW 状态

**Files:**
- Modify: `Core/Src/chassis_task.c:332-350`（LINE_CHECK_YAW case）

- [ ] **Step 1: LINE_CHECK_YAW 只判断兜底阈值，小偏差直接回 LINE_SEND**

将第 332~350 行的 `case CHASSIS_ACT_LINE_CHECK_YAW:` 整段替换为：

```c
		case CHASSIS_ACT_LINE_CHECK_YAW:
		{
			/*
			 * 直线段结束后检查 Yaw 是否偏航。
			 * 小偏差已由 LINE_SEND 中的 Vw 混合消化，这里只判断是否需要兜底原地自转。
			 */
			float yaw_err = Chassis_YawError(chassis_action.line_yaw_ref, Yaw);

			if (Chassis_AbsF(yaw_err) > CHASSIS_YAW_FALLBACK_DEG)
			{
				/* 偏差超过兜底阈值，切回原地自转修正 */
				chassis_action.turn_target_yaw = chassis_action.line_yaw_ref;
				chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;
				chassis_action.state = CHASSIS_ACT_TURN_SEND;
				break;
			}

			/* 偏差在兜底阈值内，Vw 混合会继续处理，直接走下一段直线 */
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
			break;
		}
```

- [ ] **Step 2: 确认编译通过**

在 MDK-ARM 中 Rebuild，确认无编译错误。

- [ ] **Step 3: 提交**

```bash
git add Core/Src/chassis_task.c
git commit -m "feat: simplify LINE_CHECK_YAW to fallback-only check

Vw mixing in LINE_SEND now handles small yaw deviations.
LINE_CHECK_YAW only triggers TURN_SEND when error exceeds
fallback threshold.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### 调参指南

| 现象 | 调整 |
|---|---|
| 修正太猛，底盘左右甩 | 减小 `CHASSIS_VW_MIX_KP`（如 0.3）或减小 `CHASSIS_VW_MIX_MAX`（如 5） |
| 修正太弱，还是走歪 | 增大 `CHASSIS_VW_MIX_KP`（如 0.8） |
| 频繁触发原地自转 | 增大 `CHASSIS_YAW_FALLBACK_DEG`（如 40） |
| 大偏差自转不及时 | 减小 `CHASSIS_YAW_FALLBACK_DEG`（如 20） |
