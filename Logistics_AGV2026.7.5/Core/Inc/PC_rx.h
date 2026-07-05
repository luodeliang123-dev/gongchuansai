#ifndef PC_RX_H
#define PC_RX_H

#include "main.h"

/* ============================================================
 * DMA 不定长接收
 * ============================================================ */
#define PC_RX_BUF_SIZE  256

extern volatile uint8_t  pc_rx_buf[PC_RX_BUF_SIZE];
extern volatile uint16_t pc_rx_len;
extern volatile uint8_t  pc_rx_done;

/* ============================================================
 * 帧头 / 帧尾 常量
 * ============================================================ */
#define PC_HEAD_QR         0xAB    /* 二维码扫描 */
#define PC_TAIL_QR         0xAF

#define PC_HEAD_GRAB       0xBB    /* 原料区抓取 */
#define PC_TAIL_GRAB       0xBF

#define PC_HEAD_TEMP       0xCB    /* 暂存区 */
#define PC_TAIL_TEMP       0xCF

#define PC_HEAD_RETURN     0xDC    /* 归位区放置 */
#define PC_TAIL_RETURN     0xDF

#define PC_HEAD_STACK      0xEA    /* 归位区叠料 */
#define PC_TAIL_STACK      0xEF

/* ============================================================
 * 命令字
 * ============================================================ */
#define PC_CMD_MOVE        0x03    /* 位置移动（微调/大步） */
#define PC_CMD_GRAB        0x04    /* 下爪抓取 */
#define PC_CMD_RELEASE     0x05    /* 放下物料 */
#define PC_CMD_CAM_DOWN    0x06    /* 摄像头下降 */

/* ============================================================
 * 轮径 & 像素标定 (TODO: 实测标定)
 * ============================================================ */
#define WHEEL_DIAMETER_MM    65.0f   /* 轮子外径 (mm) */
#define PIXEL_TO_MM_SCALE    0.5f    /* 像素 → mm 比例系数 */
#define PI_F                 3.14159265358979323846f

/* ============================================================
 * ACK 暗号（4 字节固定数组，暂未启用发送）
 * ============================================================ */
extern const uint8_t ACK_GRAB_DONE[4];      /* [0xBC, 0x03, 0x01, 0xBF] */
extern const uint8_t ACK_TEMP_DONE[4];      /* [0xDC, 0x03, 0x01, 0xDF] */
extern const uint8_t ACK_RETURN_DONE[4];    /* [0xDC, 0x03, 0x01, 0xDF] */
extern const uint8_t ACK_STACK_DONE[4];     /* [0xEE, 0x03, 0x01, 0xEF] */

/* ============================================================
 * 解析后的全局数据
 * ============================================================ */

/* QR 二维码数据 */
extern uint8_t  qr_put_order[3];    /* 放料顺序 (红1/绿2/蓝3) */
extern uint8_t  qr_pick_order[3];   /* 装车顺序 */
extern uint8_t  qr_received;        /* 收到新二维码 = 1 */

/* 当前帧信息 */
extern uint8_t  pc_frame_head;      /* 帧头（哪个子系统） */
extern uint8_t  pc_frame_cmd;       /* 命令字 */
extern uint8_t  pc_frame_done;      /* 收到有效帧 = 1 */
extern uint8_t  pc_frame_color;     /* Byte6 颜色 ID */

/* 0x03 移动命令 — 像素误差 + 换算后的轮圈数 */
extern int16_t  pc_cmd_dx;          /* 像素误差 X (Byte2高 Byte3低) */
extern int16_t  pc_cmd_dy;          /* 像素误差 Y (Byte4高 Byte5低) */
extern uint8_t  pc_cmd_move_flag;   /* 有新移动命令 = 1 */
extern double   pc_target_circle_A; /* A 轮目标圈数 */
extern double   pc_target_circle_B; /* B 轮目标圈数 */
extern double   pc_target_circle_C; /* C 轮目标圈数 */
extern double   pc_target_circle_D; /* D 轮目标圈数 */

/* PC 底盘控制变量 — 与 remote 的 SetVx/SetVy/Set_Chassis_Circle 独立 */
extern int32_t  pc_vx;              /* PC 发来的底盘 Vx 速度 (dy 方向) */
extern int32_t  pc_vy;              /* PC 发来的底盘 Vy 速度 (dx 方向) */
extern int32_t  pc_vw;              /* PC 发来的底盘 Vw 角速度 */
extern double   pc_circle;          /* PC 发来的目标圈数 (四轮均值) */
extern uint8_t  pc_chassis_ready;  /* =1 表示 pc_vx/pc_vy/pc_circle 已就绪，remote_task 消费后清零 */

/* 夹爪控制 — 与底盘同样的模式 */
extern uint8_t  pc_cmd_grip;        /* 原始命令: 1=grab(0x04), 2=release(0x05), pc_control_task 消费 */
extern uint8_t  pc_grip_ready;      /* 就绪: 1=抓取, 2=释放, remote_task 消费后清零 */

/* ============================================================
 * 函数声明
 * ============================================================ */
extern void PC_Rx_Init(void);
extern void PC_Tx_Send(uint8_t *data, uint16_t len);

/* 协议解析入口（pc_control_task 中调用） */
void PC_Parse_Frame(const uint8_t *buf, uint16_t len);

/* 像素误差 → 四个麦轮圈数 */
void PC_Calc_WheelCircles(int16_t dx, int16_t dy,
                          double *cA, double *cB,
                          double *cC, double *cD);

#endif
