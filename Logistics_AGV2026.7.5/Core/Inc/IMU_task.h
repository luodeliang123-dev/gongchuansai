#ifndef _IMU_TASK_H
#define _IMU_TASK_H

#include "main.h"

extern void IMU_task_Init(void);
extern float Roll,Pitch,Yaw;
extern float Yaw_Zero;       /* 上电后第一次有效 IMU 采样的 Yaw，定义逻辑 0 度 */
extern uint8_t imu_ready;    /* 第一次有效 IMU 采样完成：0=未完成，1=完成 */

#endif
