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

float   vofa_data[VOFA_CH_NUM] = {0};
uint8_t vofa_tx_buf[VOFA_CH_NUM * 4 + 4];

static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};  // JustFloat֡β




/* ��ʼ������֡βд����bufferĩβ��ֻдһ�� */
void Vofa_Init(void)
{
	
    memcpy(vofa_tx_buf + VOFA_CH_NUM * 4, tail, 4);
}

/* ���ڵ��ã������� �� ��DMA */
void Vofa_Send(void)
{
	if (huart5.gState != HAL_UART_STATE_READY)
        return;  // ��һ�η���δ��ɣ���������
	
	vofa_data[0] = 0;
	vofa_data[1] = 0;
	vofa_data[2] = 0;
	vofa_data[3] = 0;
	vofa_data[4] = 0;
	vofa_data[5] = 0;
    memcpy(vofa_tx_buf, vofa_data, VOFA_CH_NUM * 4);
    HAL_UART_Transmit_DMA(&huart5, vofa_tx_buf, sizeof(vofa_tx_buf));
}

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
