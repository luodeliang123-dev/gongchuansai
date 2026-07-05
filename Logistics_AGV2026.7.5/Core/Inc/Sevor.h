#ifndef _SEVOR_H
#define _SEVOR_H
#include "main.h"
extern void Servo_Plate_SetAngle(uint8_t angle);
extern void Servo_Clip_SetAngle(uint8_t angle);
extern void Servo_YAW_SetAngle(uint8_t angle);

#define Clip_Angle_Close 95
#define Clip_Angle_Open 20
#define Plate_Angle_1 0
#define Plate_Angle_2 90
#define Plate_Angle_3 180

#endif
