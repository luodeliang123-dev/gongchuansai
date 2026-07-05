#ifndef _MOTOR_H
#define _MOTOR_H

#include "main.h"

extern uint8_t ZDT_Chassis_SET[];
extern uint8_t ZDT_Gimbal_SET[];
extern uint8_t ZDT_YAW_SET[];
extern uint8_t ZDT_PIT_SET[];
extern void Moto_Chassis_Run(void);
extern void Moto_Gimbal_Run(void);
extern void Motor_Chassis_Send(uint8_t *cmd,uint8_t len);
extern void Motor_Gimbal_Send(uint8_t *cmd,uint8_t len);
extern void Moto_SpeedSet(int32_t spd1,int32_t spd2,int32_t spd3,int32_t spd4,double circle,uint8_t *cmd);
extern void Moto_Speed_Set_new(uint8_t id,int32_t Speed, int32_t Acc, double Circle, uint8_t *cmd);
extern void Motor_ChassisSpd_Read(uint8_t motor_id);
extern void Moto_Pit_Set(int32_t Speed, int32_t Acc, double Circle, uint8_t *cmd);
extern void Moto_Yaw_Set(int32_t Speed, int32_t Acc, double Angle, uint8_t *cmd);
extern void Moto_DownAsk(uint8_t motor_id,uint8_t *cmd);

/* UART2 电机回传 */
extern uint8_t motor_fb_done;
extern uint8_t motor_in_pos;
extern void Motor_Feedback_Poll(void);

#define ZDT_Chassis_BUFF_SIZE 57
#define ZDT_Gimbal_BUFF_SIZE 13

#endif
