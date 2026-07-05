#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "task_start.h"
#include "remote.h"

int32_t SetVx,SetVy,SetVw;
int32_t SetYawVx,SetPitVy;
int32_t SetYawAcc,SetPitAcc;
double Set_Chassis_Circle;
double Set_Yaw_Circle,Set_Pit_Circle;
int8_t SetPlateAngle;
int8_t SetClipAngle;
int8_t SetYawAngle;


volatile uint8_t  uart5_rx_buf[UART5_RX_BUF_SIZE];
volatile uint16_t uart5_rx_len;
volatile uint8_t  uart5_rx_done;

void Remote_Chassis_Route(int32_t Vx,int32_t Vy,int32_t Vw,double Circle)
{
	SetVx = Vx;
	SetVy = Vy;
	SetVw = Vw;
	Set_Chassis_Circle = Circle;
}

void Remote_Yaw_Route(int32_t YawVx, int32_t YawAcc, double YawCircle)
{
	SetYawVx = YawVx;
	SetYawAcc = YawAcc;
	Set_Yaw_Circle = YawCircle;
}

void Remote_Pit_Route(int32_t PitVy, int32_t PitAcc, double PitCircle)
{
	SetPitVy = PitVy;
	SetPitAcc = PitAcc;
	Set_Pit_Circle = PitCircle;
}

void Remote_Plate(int8_t angle)
{
	SetPlateAngle = angle;
}

void Remote_Clip(int8_t angle)
{
	SetClipAngle = angle;
}

void Remote_Yaw(int8_t angle)
{
	SetYawAngle = angle;
}
