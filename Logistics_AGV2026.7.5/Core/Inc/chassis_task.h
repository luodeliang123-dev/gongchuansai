#ifndef _CHASSIS_TASK_H
#define _CHASSIS_TASK_H

#include "main.h"

/* 仅供系统启动时创建底盘任务，remote_task 不应直接调用。 */
extern void Moto_Init(void);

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
 * 动作完成后的第一次调用返回 1，并清除本次完成事件；其余情况返回 0。
 * remote 状态机应在对应底盘移动状态中轮询此接口。
 */
extern uint8_t Chassis_Done(void);

#endif
