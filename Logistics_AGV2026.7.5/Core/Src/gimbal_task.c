#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "remote.h"
#include "remote_task.h"
#include "Sevor.h"
#include "gimbal_task.h"

static int32_t last_YawVx = 0x7FFFFFFF, last_PitVy = 0x7FFFFFFF;
static int32_t last_YawAcc = 0x7FFFFFFF, last_PitAcc = 0x7FFFFFFF;

void gimbal_task(void *argument)
{
	while(1)
	{	
		if (SetYawVx != last_YawVx || SetPitVy != last_PitVy
		    || SetYawAcc != last_YawAcc || SetPitAcc != last_PitAcc)
		{
			last_YawVx = SetYawVx;
			last_PitVy = SetPitVy;
			last_YawAcc = SetYawAcc;
			last_PitAcc = SetPitAcc;
			Moto_Yaw_Set(SetYawVx, SetYawAcc, Set_Yaw_Circle, ZDT_YAW_SET);
			
			Moto_Pit_Set(SetPitVy, SetPitAcc, Set_Pit_Circle, ZDT_PIT_SET);

			Motor_Gimbal_Send(ZDT_YAW_SET,ZDT_Gimbal_BUFF_SIZE);//向电机发出信号
			osDelay(5);
			
			Motor_Gimbal_Send(ZDT_PIT_SET,ZDT_Gimbal_BUFF_SIZE);//向电机发出信号
			osDelay(5);
		
			Moto_Gimbal_Run();//驱动电机
			osDelay(5);
		}
//		Moto_Gimbal_Run();//驱动电机
		osDelay(5);
		Servo_Plate_SetAngle(SetPlateAngle);//物料盘
		
		Servo_Clip_SetAngle(SetClipAngle);//夹爪
		
		Servo_YAW_SetAngle(SetYawAngle);
		

		
		
	}
}
	
void gimbal_task_Init(void)
{
	 osThreadAttr_t gimbal_task_attr = {
	.name = "gimbal_task",
	.stack_size = 512 * 4,
	.priority = osPriorityLow
  };
  osThreadNew(gimbal_task,NULL,&gimbal_task_attr);
}
