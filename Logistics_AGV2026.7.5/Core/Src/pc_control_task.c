#include "pc_control_task.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "PC_rx.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

#define VISION_MOVE_SPEED  30   /* vision 微调时的底盘固定速度，按实际调 */

static void pc_control_task(void *argument)
{
    while (1)
    {
        /* ── 接收 ── */
        if (pc_rx_done)
        {
            uint16_t len = pc_rx_len;
            uint8_t  buf[PC_RX_BUF_SIZE];
            memcpy(buf, (const void *)pc_rx_buf, len);

            PC_Parse_Frame(buf, len);
            pc_rx_done = 0;
        }

        /* ── vision 0x03 移动 → 写 pc_vx / pc_vy / pc_circle ── */
        if (pc_cmd_move_flag)
        {
            /* 方向来自像素误差的正负号 */
            if      (pc_cmd_dy > 0) pc_vx =  VISION_MOVE_SPEED;
            else if (pc_cmd_dy < 0) pc_vx = -VISION_MOVE_SPEED;
            else                    pc_vx = 0;

            if      (pc_cmd_dx > 0) pc_vy =  VISION_MOVE_SPEED;
            else if (pc_cmd_dx < 0) pc_vy = -VISION_MOVE_SPEED;
            else                    pc_vy = 0;

            pc_vw = 0;

            /* 四轮圈数取均值 */
            double total = (fabs(pc_target_circle_A) + fabs(pc_target_circle_B)
                          + fabs(pc_target_circle_C) + fabs(pc_target_circle_D)) / 4.0;
            if (total < 0.001) total = 0.01;
            pc_circle = total;

            pc_chassis_ready = 1;                  /* 通知 remote_task：数据就绪 */
            pc_cmd_move_flag = 0;
        }

        /* ── 0x04/0x05 夹爪 → pc_grip_ready ── */
        if (pc_cmd_grip)
        {
            pc_grip_ready = pc_cmd_grip;       /* 1=抓取 2=释放 */
            pc_cmd_grip = 0;
        }

        osDelay(10);
    }
}

void pc_control_task_Init(void)
{
    osThreadAttr_t attr = {
        .name       = "pc_control",
        .stack_size = 768 * 4,
        .priority   = osPriorityLow
    };
    osThreadNew(pc_control_task, NULL, &attr);
}
