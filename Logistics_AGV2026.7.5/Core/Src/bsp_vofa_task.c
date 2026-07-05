#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "bsp_vofa_task.h"

void bsp_vofa_task(void *argument)
{
	
	while(1)
	{
//		vofa_send_chassis();
//		osDelay(50);
	}
		
}

void bsp_vofa_Init(void)
{
	 osThreadAttr_t bsp_vofa_attr = {
	.name = "bsp_vofa",
	.stack_size = 512 * 4,
	.priority = osPriorityLow
  };
  osThreadNew(bsp_vofa_task,NULL,&bsp_vofa_attr);
}


