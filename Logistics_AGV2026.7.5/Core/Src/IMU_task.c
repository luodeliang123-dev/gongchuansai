#include "IMU_task.h"
#include "imu.h"
#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "task_start.h"
#include "remote.h"
#include "remote_task.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "Sevor.h"

float Roll,Pitch,Yaw;
float Yaw_Zero = 0.0f;
uint8_t imu_ready = 0;
void IMU_task(void *argument)
{
	
	while(1)
	{
		IMU_read(&Roll,&Pitch,&Yaw);
		if (!imu_ready)
		{
			Yaw_Zero = Yaw;
			imu_ready = 1;
		}
		osDelay(5);
	}
		
}

void IMU_task_Init(void)
{
	 osThreadAttr_t IMU_attr = {
	.name = "imu",
	.stack_size = 512 * 4,
	.priority = osPriorityLow
  };
  osThreadNew(IMU_task,NULL,&IMU_attr);
}
