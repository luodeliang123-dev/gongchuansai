#include "bsp_vofa.h"
#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include <string.h>
#include <stdio.h>
#include "remote.h"
#include "PC_rx.h"
#include "remote_task.h"

extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
volatile uint8_t  uart2_rx_buf[UART2_RX_BUF_SIZE];
volatile uint16_t uart2_rx_len;
volatile uint8_t  uart2_rx_done;


void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)//回调函数，其实有点拉屎了。接收电机回传的速度信息和接收上位机的命令都在这
{
    if (huart->Instance == USART2)
    {
        uart2_rx_len  = Size;
        uart2_rx_done = 1;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, (uint8_t *)uart2_rx_buf, UART2_RX_BUF_SIZE);
    } else if (huart->Instance == UART5)
    {
        uart5_rx_len = Size;
        uart5_rx_done = 1;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t *)uart5_rx_buf, UART5_RX_BUF_SIZE);
    }
	else if (huart->Instance == USART3)
	{
		extern volatile uint16_t pc_rx_len;
		extern volatile uint8_t  pc_rx_done;
		pc_rx_len  = Size;
		pc_rx_done = 1;
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t *)pc_rx_buf, PC_RX_BUF_SIZE);
	}
}
