#include "Sevor.h"
#include "main.h"
#include <string.h>

//extern USART_HandleTypeDef husart3;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;


//#define Sevor_DataSize 16
//#define CMD_MAX_LEN 128
//char cmd_queue[Sevor_DataSize][CMD_MAX_LEN];
//volatile uint8_t q_head = 0;   // 队头（DMA发送取走位置）
//volatile uint8_t q_tail = 0;   // 队尾（应用程序存入位置）
//volatile uint8_t q_count = 0;  // 队列中当前指令数

//int Servo_SendQueue(const char *cmd)
//{
//	if(q_count >= Sevor_DataSize)
//	{
//		return -1;
//	}
//	strcpy(cmd_queue[q_tail],cmd);
//	q_tail = (q_tail + 1) % Sevor_DataSize;
//	q_count++;
//	if(q_count == 1)
//	{
//		 HAL_USART_Transmit_DMA(&husart3,
//                              (uint8_t*)cmd_queue[q_head],
//                              strlen(cmd_queue[q_head]));
//	}
//	return 0; 
//}
void Servo_Plate_SetAngle(uint8_t angle)
{
    if (angle > 180) angle = 180;
    // 脉宽 500~2500 us 对应 CCR 500~2500
    uint16_t pulse = (uint16_t)(500 + (angle / 180.0f) * 2000);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

void Servo_Clip_SetAngle(uint8_t angle)
{
    if (angle > 100) angle = 100;
    // 脉宽 500~2500 us 对应 CCR 500~2500
    uint16_t pulse = (uint16_t)(500 + (angle / 180.0f) * 2000);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
}

void Servo_YAW_SetAngle(uint8_t angle)
{
    if (angle > 100) angle = 100;
    // 脉宽 500~2500 us 对应 CCR 500~2500
    uint16_t pulse = (uint16_t)(500 + (angle / 180.0f) * 2000);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pulse);
}
