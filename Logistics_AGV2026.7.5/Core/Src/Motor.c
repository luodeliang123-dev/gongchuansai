#include "Motor.h"
#include "math.h"
#include <stdlib.h>
#include <string.h>
#include "bsp_vofa.h"
#include "FreeRTOS.h"
#include "task.h"

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart6;
uint8_t ZDT_Chassis_SET[] = 
{
//	0x00,0xAA,0x00,0x35,// 35
//	
//	/*************位置模式命令*****************/
//	0x01,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x02,0x01,0x6B,
//    0x02,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x02,0x01,0x6B,
//    0x03,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x02,0x01,0x6B,
//    0x04,0xFD,0x01,0x00,0x00,0xFF,0x00,0x00,0x00,0x00,0x02,0x01,0x6B,
//	
//	0x6B
	
	0x01,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x02,0x00,0x6B
};


uint8_t ZDT_YAW_SET[] = 
{
	
	
	/*************位置模式命令*****************/
	0x01,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x01,0x01,0x6B,
  

};

uint8_t ZDT_PIT_SET[] = 
{
	
	
	/*************位置模式命令*****************/
	
    0x02,0xFD,0x01,0x01,0xF4,0xFF,0x00,0x00,0x0C,0x80,0x01,0x01,0x6B,

};


uint8_t ZDT_ANGLE_READ_M1[] = {0x01,0x11,0x18,0x36,0x00,0x64, 0x6B};
uint8_t ZDT_ANGLE_READ_M2[] = {0x02,0x11,0x18,0x36,0x00,0x64, 0x6B};
uint8_t ZDT_ANGLE_READ_M3[] = {0x03,0x11,0x18,0x36,0x00,0x64, 0x6B};
uint8_t ZDT_ANGLE_READ_M4[] = {0x04,0x11,0x18,0x36,0x00,0x64, 0x6B};

uint8_t ZDT_ANGLE_READSTOP_M1[] = {0x01, 0x11, 0x18, 0x36, 0x00, 0x00, 0x6B};
uint8_t ZDT_ANGLE_READSTOP_M2[] = {0x02, 0x11, 0x18, 0x36, 0x00, 0x00, 0x6B};
uint8_t ZDT_ANGLE_READSTOP_M3[] = {0x03, 0x11, 0x18, 0x36, 0x00, 0x00, 0x6B};
uint8_t ZDT_ANGLE_READSTOP_M4[] = {0x04, 0x11, 0x18, 0x36, 0x00, 0x00, 0x6B};

void Moto_Chassis_Run(void)
{
	static  uint8_t ZDT_RUN[] = {0x00,0xFF,0X66,0x6B};
	HAL_UART_Transmit_DMA(&huart2,ZDT_RUN,sizeof(ZDT_RUN));
}

void Moto_Gimbal_Run(void)
{
	static  uint8_t ZDT_RUN[] = {0x00,0xFF,0X66,0x6B};
	HAL_UART_Transmit_DMA(&huart6,ZDT_RUN,sizeof(ZDT_RUN));
}

void Motor_Chassis_Send(uint8_t *cmd,uint8_t len)
{
	HAL_UART_Transmit_DMA(&huart2,cmd,len);
	
}

void Motor_Gimbal_Send(uint8_t *cmd,uint8_t len)
{
	HAL_UART_Transmit_DMA(&huart6,cmd,len);
	
}

void Motor_ChassisSpd_Read(uint8_t motor_id)
{
	switch (motor_id)
	{
		case 1:
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READ_M1, sizeof(ZDT_ANGLE_READ_M1));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M2, sizeof(ZDT_ANGLE_READSTOP_M2));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M3, sizeof(ZDT_ANGLE_READSTOP_M3));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M4, sizeof(ZDT_ANGLE_READSTOP_M4));
			osDelay(5);
			break;

		case 2:
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READ_M2, sizeof(ZDT_ANGLE_READ_M2));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M1, sizeof(ZDT_ANGLE_READSTOP_M1));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M3, sizeof(ZDT_ANGLE_READSTOP_M3));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M4, sizeof(ZDT_ANGLE_READSTOP_M4));
			osDelay(5);
			break;

		case 3:
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READ_M3, sizeof(ZDT_ANGLE_READ_M3));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M1, sizeof(ZDT_ANGLE_READSTOP_M1));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M2, sizeof(ZDT_ANGLE_READSTOP_M2));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M4, sizeof(ZDT_ANGLE_READSTOP_M4));
			osDelay(5);
			break;

		case 4:
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READ_M4, sizeof(ZDT_ANGLE_READ_M4));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M1, sizeof(ZDT_ANGLE_READSTOP_M1));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M2, sizeof(ZDT_ANGLE_READSTOP_M2));
			osDelay(5);
			HAL_UART_Transmit_DMA(&huart2, ZDT_ANGLE_READSTOP_M3, sizeof(ZDT_ANGLE_READSTOP_M3));
			osDelay(5);
			break;
	}
}

void Moto_SpeedSet(int32_t spd1,int32_t spd2,int32_t spd3,int32_t spd4,double circle,uint8_t *cmd)
{
	int32_t pulse = circle * 3200;  // 默认 16 细分，1 圈 = 3200 脉冲
	
	cmd[6] = spd1 > 0 ? 1 : 0;
	cmd[7] = (abs(spd1) >> 8) & 0xFF;
	cmd[8] = abs(spd1) & 0xFF;
	cmd[10] = (pulse >> 24) & 0xFF;           
    cmd[11] = (pulse >> 16) & 0xFF;           
    cmd[12] = (pulse >> 8)  & 0xFF;          
    cmd[13] = pulse & 0xFF;                   
	
	cmd[19] = spd2 > 0 ? 1 : 0;
	cmd[20] = (abs(spd2) >> 8) & 0xFF;
	cmd[21] = abs(spd2) & 0xFF;
	cmd[23] = (pulse >> 24) & 0xFF;
    cmd[24] = (pulse >> 16) & 0xFF;
    cmd[25] = (pulse >> 8)  & 0xFF;
    cmd[26] = pulse & 0xFF;
	
	cmd[32] = spd3 > 0 ? 1 : 0;
	cmd[33] = (abs(spd3) >> 8) & 0xFF;
	cmd[34] = abs(spd3) & 0xFF;
	cmd[36] = (pulse >> 24) & 0xFF;
    cmd[37] = (pulse >> 16) & 0xFF;
    cmd[38] = (pulse >> 8)  & 0xFF;
    cmd[39] = pulse & 0xFF;
	
	cmd[45] = spd4 > 0 ? 1 : 0;
	cmd[46] = (abs(spd4) >> 8) & 0xFF;
	cmd[47] = abs(spd4) & 0xFF;
	cmd[49] = (pulse >> 24) & 0xFF;
    cmd[50] = (pulse >> 16) & 0xFF;
    cmd[51] = (pulse >> 8)  & 0xFF;
    cmd[52] = pulse & 0xFF;              
	
	
}

void Moto_Pit_Set(int32_t Speed, int32_t Acc, double Circle, uint8_t *cmd)
{
	int32_t YAWpulse = (int32_t)(Circle * 3200.0);  // 默认 16 细分，1 圈 = 3200 脉冲


	cmd[2] = Speed > 0 ? 1 : 0;
	cmd[3] = (abs(Speed) >> 8) & 0xFF;
	cmd[4] = abs(Speed) & 0xFF;
	cmd[5] = Acc & 0xFF;               // 加速度 0-255，0=直接启动
	cmd[6] = (YAWpulse >> 24) & 0xFF;
    cmd[7] = (YAWpulse >> 16) & 0xFF;
    cmd[8] = (YAWpulse >> 8)  & 0xFF;
    cmd[9] = YAWpulse & 0xFF;

}

void Moto_Yaw_Set(int32_t Speed, int32_t Acc, double Angle, uint8_t *cmd)
{
	int32_t YAWpulse = (int32_t)(Angle * 3200.0 / 360.0);  // 默认 16 细分，1 圈 = 3200 脉冲


	cmd[2] = Speed > 0 ? 1 : 0;
	cmd[3] = (abs(Speed) >> 8) & 0xFF;
	cmd[4] = abs(Speed) & 0xFF;
	cmd[5] = Acc & 0xFF;               // 加速度 0-255，0=直接启动
	cmd[6] = (YAWpulse >> 24) & 0xFF;
    cmd[7] = (YAWpulse >> 16) & 0xFF;
    cmd[8] = (YAWpulse >> 8)  & 0xFF;
    cmd[9] = YAWpulse & 0xFF;

}

void Moto_Speed_Set_new(uint8_t id,int32_t Speed, int32_t Acc, double Circle, uint8_t *cmd)
{
	int32_t YAWpulse = Circle * 3200;  // 默认 16 细分，1 圈 = 3200 脉冲

	cmd[0] = id;
	cmd[2] = Speed > 0 ? 1 : 0;
	cmd[3] = (abs(Speed) >> 8) & 0xFF;
	cmd[4] = abs(Speed) & 0xFF;
	cmd[5] = Acc & 0xFF;               // 加速度 0-255，0=直接启动
	cmd[6] = (YAWpulse >> 24) & 0xFF;
    cmd[7] = (YAWpulse >> 16) & 0xFF;
    cmd[8] = (YAWpulse >> 8)  & 0xFF;
    cmd[9] = YAWpulse & 0xFF;
	
	HAL_UART_Transmit_DMA(&huart2,cmd,13);

}

void Moto_DownAsk(uint8_t motor_id,uint8_t *cmd)
{
	switch(motor_id)
	{
		case 1:
			cmd[15] = 0x01;
			cmd[28] = 0x00;
			cmd[41] = 0x00;
			cmd[54] = 0x00;
			break;
		case 2:
			cmd[15] = 0x00;
			cmd[28] = 0x01;
			cmd[41] = 0x00;
			cmd[54] = 0x00;
			break;
		case 3:
			cmd[15] = 0x00;
			cmd[28] = 0x00;
			cmd[41] = 0x01;
			cmd[54] = 0x00;	
			break;
		case 4:
			cmd[15] = 0x00;
			cmd[28] = 0x00;
			cmd[41] = 0x00;
			cmd[54] = 0x01;
			break;
	}
}

/*
 * 到位帧: [ID] [FD] [9F] [6B]，4 字节
 */
static void Motor_Feedback_Parse(const uint8_t *buf, uint16_t len)
{
//	if (len < 4) return;

	if (    /* 电机 ID */
	    buf[1] == 0xFD &&                       /* 功能码 */
	    buf[2] == 0x9F                        /* 到位标志 */
	    )                         /* 校验码 */
	{
		motor_in_pos = 1;
	}
}

uint8_t motor_fb_done = 0;
uint8_t motor_in_pos = 0;

/* 轮询入口：由 chassis_task 调用 */
void Motor_Feedback_Poll(void)
{
	if (uart2_rx_done == 0) return;

	uint8_t  local_buf[UART2_RX_BUF_SIZE];
	uint16_t local_len;

	taskENTER_CRITICAL();
	local_len = uart2_rx_len;
	memcpy(local_buf, (const void *)uart2_rx_buf, local_len);
	memset((void *)uart2_rx_buf, 0, local_len);  /* 清掉已消费数据，防止 DMA 重启回调反复触发旧帧 */
	uart2_rx_done = 0;
	taskEXIT_CRITICAL();

	Motor_Feedback_Parse(local_buf, local_len);
	motor_fb_done = 1;
}
