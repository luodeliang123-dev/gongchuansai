#ifndef _CHASSIS_TASK_H
#define _CHASSIS_TASK_H

#include "main.h"

extern void chassic_task(void *argument);
extern void Moto_Init(void);

extern uint8_t motor_down;

/* 简单动作层：适合位置模式电机，一段一段发命令，等到位后再发下一段 */
extern void Chassis_MoveHoldYawStart(int32_t vx, int32_t vy, double total_circle);
extern void Chassis_TurnToYawStart(float target_yaw);
extern void Chassis_TurnRelativeStart(float delta_yaw);
extern void Chassis_ActionStop(void);
extern uint8_t Chassis_ActionBusy(void);
extern uint8_t Chassis_ActionDone(void);

#endif
