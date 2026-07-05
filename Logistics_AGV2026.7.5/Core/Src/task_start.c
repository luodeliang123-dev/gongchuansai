#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "task_start.h"
#include "remote_task.h"
#include "gimbal_task.h"
#include "pc_control_task.h"
#include "IMU_task.h"

void Task_Start(void)
{
	Moto_Init();
//	bsp_vofa_Init();
	remote_task_Init();
	gimbal_task_Init();
	pc_control_task_Init();
	IMU_task_Init();
}
