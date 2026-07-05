#ifndef _BSP_TASK_H
#define _BSP_TASK_H
#include "main.h"

#define UART2_RX_BUF_SIZE  64

extern volatile uint8_t  uart2_rx_buf[UART2_RX_BUF_SIZE];
extern volatile uint16_t uart2_rx_len;
extern volatile uint8_t  uart2_rx_done;

extern void bsp_vofa_Init(void);

#endif
