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
#include "PC_rx.h"

#define PIT_Zero 0
#define PIT_Middle 1.4
#define PIT_Under 1.58

 typedef enum
 {
	/*
		START:起始点
		QRCode:二维码
		Plate:原料区
		Placement1:粗加工区
		Placement2:暂存区

		Pick:抓起
		Stand:放下
	 */
	START_TO_QRCode,
	Scan_QRCode,
	QRCode_TO_Plate,
	PLATE_Pick_FIRST,
	Plate_To_Placement1_First,
	Placement1_Stand_First,
	Placement1_Pick_First,
	Placement1_To_Placement2,
	Placement2_Stand,

	Placement2_TO_Plate,
	Plate_Pick_Second,
	Plate_To_Placement1_Second,
	Placement1_Stand_Second,
	Placement1_Pick_Second,
	Placement1_To_Placement2_Second,
	Placement2_Stand_Second,
	Placement2_TO_START

 }remote_statue;

 remote_statue sport_remote = START_TO_QRCode;

/* 起点到二维码区的底盘直行距离，单位：电机圈数，需要按实际场地调 */
#define START_TO_QRCODE_CIRCLE  10

volatile static uint8_t start_to_qrcode_started = 0; /* START_TO_QRCode 状态的动作启动标志：0=还没启动底盘动作，1=已启动，避免 10ms 循环里重复启动 */





void remote_task(void *argument)
{
   while(1)
    {
      

		switch(sport_remote)
		{
			case(START_TO_QRCode):
			{
//				Remote_Clip(Clip_Angle_Close);
//				Remote_Plate(Plate_Angle_3);
//				Remote_Yaw(180);
				Remote_Yaw_Route(30, 10, yaw_out);
				Remote_Pit_Route(10, 1, PIT_Middle);

				/* 底盘动作只启动一次，后续由 chassis_task 分段执行和航向修正 */
//				if (start_to_qrcode_started == 0)
//				{
//					Chassis_MoveHoldYawStart(50, 0, START_TO_QRCODE_CIRCLE);
////					Chassis_TurnRelativeStart(90);
//					start_to_qrcode_started = 1;
//				}
				if(pc_chassis_ready == 1)
				{
					pc_chassis_ready = 0;
					Chassis_MoveHoldYawStart(pc_vx, pc_vy, pc_circle);

				}
				if (pc_grip_ready == 1) 
					{
						Remote_Clip(Clip_Angle_Close);   // 抓
						pc_grip_ready = 0;
					} else if (pc_grip_ready == 2) 
					{
						Remote_Clip(Clip_Angle_Open);    // 放
						pc_grip_ready = 0;
					}
					
//				if (Chassis_ActionDone())
//				{
//					sport_remote = Scan_QRCode;
//					start_to_qrcode_started = 0;
//					motor_down = 0;
//				}
			}
			break;
			case(Scan_QRCode):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = QRCode_TO_Plate;
					motor_in_pos = 0;
				}
			}
			break;
			case(QRCode_TO_Plate):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = PLATE_Pick_FIRST;
					motor_in_pos = 0;
				}
			}
			break;
			case(PLATE_Pick_FIRST):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Plate_To_Placement1_First;
					motor_in_pos = 0;
				}
			}
			break;
			case(Plate_To_Placement1_First):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_Stand_First;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_Stand_First):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_Pick_First;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_Pick_First):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_To_Placement2;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_To_Placement2):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement2_Stand;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement2_Stand):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement2_TO_Plate;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement2_TO_Plate):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Plate_Pick_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Plate_Pick_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Plate_To_Placement1_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Plate_To_Placement1_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_Stand_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_Stand_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_Pick_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_Pick_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement1_To_Placement2_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement1_To_Placement2_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement2_Stand_Second;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement2_Stand_Second):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = Placement2_TO_START;
					motor_in_pos = 0;
				}
			}
			break;
			case(Placement2_TO_START):
			{

				if (motor_in_pos == 1)
				{
					sport_remote = START_TO_QRCode;
					motor_in_pos = 0;
				}
			}
			break;

			default:
			{

				sport_remote = START_TO_QRCode;
			}
			break;


		};

		osDelay(10);                           /* 10ms 轮询 */

    }
}

void remote_task_Init(void)
{
	 osThreadAttr_t remote_task_attr = {
	.name = "remote_task",
	.stack_size = 512 * 4,
	.priority = osPriorityLow
  };
  osThreadNew(remote_task,NULL,&remote_task_attr);
}
