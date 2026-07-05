#include "imu.h"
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

extern I2C_HandleTypeDef hi2c1;


void IMU_Init(void)
{
    uint8_t unlock[2] = {0x88, 0xB5};
    uint8_t rate[2]   = {0x0B, 0x00};   // 0x000B = 200Hz
    uint8_t save[2]   = {0x00, 0x00};   // 保存
    // 解锁
    HAL_I2C_Mem_Write(&hi2c1, 0xA0, 0x69, I2C_MEMADD_SIZE_8BIT, unlock, 2, 100);
    HAL_Delay(2);
    // 写输出速率到 RRATE (0x03)
    HAL_I2C_Mem_Write(&hi2c1, 0xA0, 0x03, I2C_MEMADD_SIZE_8BIT, rate, 2, 100);
    //HAL_Delay(2);
     //保存到 SAVE (0x00)
    HAL_I2C_Mem_Write(&hi2c1, 0xA0, 0x00, I2C_MEMADD_SIZE_8BIT, save, 2, 100);
}
void IMU_read(float*Roll,float*Pitch,float*Yaw)
{
    uint8_t IMU_Data[6];

    HAL_I2C_Mem_Read(
                        &hi2c1,
                        (0x50 << 1),
                        0x3D,
                        I2C_MEMADD_SIZE_8BIT,
                        IMU_Data,
                        6,
                        100
                    );
    
    *Roll = ((IMU_Data[1] << 8) | IMU_Data[0])/ 32768.0f * 180.0f;
    *Pitch = ((IMU_Data[3] << 8) | IMU_Data[2])/ 32768.0f * 180.0f;
    *Yaw = ((IMU_Data[5] << 8) | IMU_Data[4])/ 32768.0f * 180.0f;
}

