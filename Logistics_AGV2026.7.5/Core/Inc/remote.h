#ifndef _REMOTE_H
#define _REMOTE_H

#include "main.h"

#define UART5_RX_BUF_SIZE  128
extern volatile uint8_t  uart5_rx_buf[UART5_RX_BUF_SIZE];
extern volatile uint16_t uart5_rx_len;
extern volatile uint8_t  uart5_rx_done;

extern int32_t SetVx,SetVy,SetVw;
extern int32_t SetYawVx,SetPitVy;
extern int32_t SetYawAcc,SetPitAcc;
extern double Set_Chassis_Circle;
extern double Set_Yaw_Circle,Set_Pit_Circle;

extern void Remote_Chassis_Route(int32_t Vx,int32_t Vy,int32_t Vw,double Circle);
extern void Remote_Yaw_Route(int32_t YawVx, int32_t YawAcc, double YawCircle);
extern void Remote_Pit_Route(int32_t PitVy, int32_t PitAcc, double PitCircle);

extern int8_t SetPlateAngle;
extern int8_t SetClipAngle;
extern int8_t SetYawAngle;

extern void Remote_Plate(int8_t angle);
extern void Remote_Clip(int8_t angle);
extern void Remote_Yaw(int8_t angle);

#endif
