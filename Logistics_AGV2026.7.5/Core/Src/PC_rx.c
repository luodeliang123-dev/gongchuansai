#include "PC_rx.h"
#include <string.h>
#include <stdlib.h>

/* 使用 main.c 中 CubeMX 生成的 USART3 句柄（硬件链路已在 HAL_UART_MspInit 配置完毕） */
extern UART_HandleTypeDef huart3;

/* ============================================================
 * DMA 接收缓冲
 *   pc_rx_buf[] : 环形 DMA 缓冲，USART3(IDLE+DMA) 硬件自动写入
 *   pc_rx_len   : HAL_UARTEx_RxEventCallback 回调中记录的本帧字节数
 *   pc_rx_done   : =1 表示收到完整一帧，等待 pc_control_task 消费
 * ============================================================ */
volatile uint8_t  pc_rx_buf[PC_RX_BUF_SIZE];
volatile uint16_t pc_rx_len;
volatile uint8_t  pc_rx_done;

/* ============================================================
 * ACK 应答数组（4 字节定长暗号，暂未启用）
 *
 *   协议要求 MCU 在底盘停稳后回传特定暗号通知香橙派继续下一阶段。
 *   数组已按协议文档填充完毕，待底盘静止判定逻辑做好后调用 PC_Tx_Send() 发送。
 *
 *   ACK_GRAB_DONE    → 原料区微调就位
 *   ACK_TEMP_DONE    → 暂存区一阶段放料就位
 *   ACK_RETURN_DONE  → 归位区精调就位（与暂存区暗号相同）
 *   ACK_STACK_DONE   → 叠料区微调就位
 * ============================================================ */
const uint8_t ACK_GRAB_DONE[4]   = {0xBC, 0x03, 0x01, 0xBF};
const uint8_t ACK_TEMP_DONE[4]   = {0xDC, 0x03, 0x01, 0xDF};
const uint8_t ACK_RETURN_DONE[4] = {0xDC, 0x03, 0x01, 0xDF};
const uint8_t ACK_STACK_DONE[4]  = {0xEE, 0x03, 0x01, 0xEF};

/* ============================================================
 * 解析后的全局数据
 *
 *   所有字段由 PC_Parse_Frame() 根据帧内容填充，各 RTOS 任务轮询消费。
 *   消费完毕后由任务自行清零对应标志位。
 * ============================================================ */

/* ── QR 二维码数据 ──
 *   qr_put_order[3]  : 原料区放料顺序  (1=红 2=绿 3=蓝)
 *   qr_pick_order[3] : 暂存区装车顺序
 *   qr_received      : 新二维码帧标志，任务处理完后清零
 */
uint8_t  qr_put_order[3];
uint8_t  qr_pick_order[3];
uint8_t  qr_received;

/* ── 当前帧通用信息 ──
 *   每收到一帧有效控制帧 (0xBB/CB/DC/EA) 都会刷新以下字段：
 *     pc_frame_head  : 帧头 → 标识来自哪个子系统
 *     pc_frame_cmd   : 命令字 (0x03 移动 / 0x04 抓取 / 0x05 释放 / 0x06 降摄像头)
 *     pc_frame_color : 目标颜色 ID
 *     pc_frame_done  : 新帧标志，任务处理完后清零
 */
uint8_t  pc_frame_head;
uint8_t  pc_frame_cmd;
uint8_t  pc_frame_done;
uint8_t  pc_frame_color;

/* ── 0x03 位置移动命令 ──
 *   收到 0x03 帧时同步填充以下全部字段：
 *     pc_cmd_dx / pc_cmd_dy  : 香橙派发来的像素误差（int16，已包含正负号）
 *     pc_target_circle_A~D   : PC_Calc_WheelCircles() 换算后的四轮目标圈数
 *     pc_cmd_move_flag        : 新移动命令标志，任务处理完后清零
 *
 *   使用方式：底盘任务检测到 pc_cmd_move_flag==1 →
 *     将 target_circle 传入 Moto_SpeedSet() / Motor_Chassis_Send() 执行位移。
 */
int16_t  pc_cmd_dx;
int16_t  pc_cmd_dy;
uint8_t  pc_cmd_move_flag;
double   pc_target_circle_A;
double   pc_target_circle_B;
double   pc_target_circle_C;
double   pc_target_circle_D;

/* PC 底盘控制变量 — 与 remote 的 SetVx/SetVy/Set_Chassis_Circle 独立 */
int32_t  pc_vx;
int32_t  pc_vy;
int32_t  pc_vw;
double   pc_circle;
uint8_t  pc_chassis_ready;

uint8_t  pc_cmd_grip;
uint8_t  pc_grip_ready;

/* ============================================================================
 * PC_Rx_Init — 启动 USART3 的 DMA + IDLE 不定长接收
 * ============================================================================
 *
 * 调用后硬件自动将 USART3 收到的每个字节经 DMA1_Stream1 搬运到 pc_rx_buf[]。
 * 当总线出现一个字节以上的空闲（IDLE），硬件触发 USART3_IRQn →
 * HAL_UART_IRQHandler() → HAL_UARTEx_RxEventCallback()，由 bsp_vofa.c 中的
 * 回调记录本帧长度 pc_rx_len 并置 pc_rx_done=1。
 *
 * 本函数在 main() 初始化阶段调用一次即可，无需反复重启（回调中会重新调用）。
 * ============================================================================ */
void PC_Rx_Init(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, pc_rx_buf, PC_RX_BUF_SIZE);
}

/* ============================================================================
 * PC_Tx_Send — 阻塞式 UART 发送（用于回复香橙派 ACK 暗号）
 * ============================================================================
 *
 * 参数  data : 待发送字节数组
 *       len  : 字节数（通常为 4，即 ACK 暗号长度）
 * 返回  无
 *
 * 内部调用 HAL_UART_Transmit()，100ms 超时。发送期间阻塞当前任务。
 * 适用于低频短包回复（ACK 仅 4 字节 @115200 ≈ 0.35ms），不适合批量数据流。
 * ============================================================================ */
void PC_Tx_Send(uint8_t *data, uint16_t len)
{
    HAL_UART_Transmit(&huart3, data, len, 100);
}

/* ============================================================================
 * PC_Calc_WheelCircles — 将香橙派发来的像素误差换算为四轮目标圈数
 * ============================================================================
 *
 * 输入  dx, dy : 香橙派计算的像素误差（int16，已含正负方向，大端字节序）
 * 输出  cA~cD  : 四轮转动圈数（double，正值=前进/右移，负值=后退/左移）
 *
 * 换算链路（三步）：
 * ┌──────────────┐    × PIXEL_TO_MM_SCALE     ┌──────────────┐
 * │ 像素误差 (px) │ ──────────────────────────→ │ 物理距离 (mm) │
 * └──────────────┘                             └──────┬───────┘
 *        dx → 左右(mm)    dy → 前后(mm)              │
 *                                          ÷ (π × WHEEL_DIAMETER_MM)
 *                                                    ↓
 * ┌──────────────┐   麦轮解算 (Vw=0)      ┌──────────────┐
 * │ 各轮圈数 (圈) │ ←────────────────────── │ 前后/左右圈数  │
 * └──────────────┘                         └──────────────┘
 *   A =  Vy + Vx      B =  Vy - Vx
 *   C = -Vy - Vx      D = -Vy + Vx
 *
 * 坐标约定：图像 X 轴 → 底盘左右 (Vy)，图像 Y 轴 → 底盘前后 (Vx)
 *
 * 使用方式：每次收到 0x03 帧时由 pc_parse_ctrl() 自动调用，
 * 输出值存入 pc_target_circle_A~D 供底盘任务直接喂给 Moto_SpeedSet()。
 *
 * 标定提示：PIXEL_TO_MM_SCALE 和 WHEEL_DIAMETER_MM 定义在 PC_rx.h，
 * 需根据实车实测后修改。
 * ============================================================================ */
void PC_Calc_WheelCircles(int16_t dx, int16_t dy,
                          double *cA, double *cB,
                          double *cC, double *cD)
{
    /* 像素 → 距离 (mm) */
    double mm_x = dx * PIXEL_TO_MM_SCALE;   /* 左右 */
    double mm_y = dy * PIXEL_TO_MM_SCALE;   /* 前后 */

    /* 距离 → 轮圈数 */
    double wheel_circ = PI_F * WHEEL_DIAMETER_MM;
    double turn_x = mm_x / wheel_circ;      /* 左右移动圈数 */
    double turn_y = mm_y / wheel_circ;      /* 前后移动圈数 */

    /* 麦轮解算 */
    *cA =  turn_x + turn_y;
    *cB = -turn_x + turn_y;
    *cC = -turn_x - turn_y;
    *cD =  turn_x - turn_y;
}

/* ============================================================================
 * be16_to_i16 — 大端 2 字节 → int16 解码
 * ============================================================================
 *
 * 香橙派通过串口发送的 X/Y 像素误差使用大端字节序（高字节在前）。
 * 例如 -2 的 int16 补码为 0xFFFE，线路上先发 0xFF 再发 0xFE。
 * 本函数将收到的两个字节按大端拼回 int16，补码负数自动还原。
 * ============================================================================ */
static inline int16_t be16_to_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* ============================================================
 * 内部解析函数 (static — 仅 PC_Parse_Frame 调用)
 * ============================================================ */

/* ── pc_parse_qr — 二维码帧解析 ──
 *
 *   帧格式: [AB] [放0] [放1] [放2] [装0] [装1] [装2] [AF]
 *   Byte 1-3 : 原料区放料顺序（红=1 绿=2 蓝=3）
 *   Byte 4-6 : 暂存区重夹装车顺序
 *   Byte 0/7 : 帧头 0xAB / 帧尾 0xAF（调用前已校验）
 *
 *   效果：填充 qr_put_order[3] / qr_pick_order[3]，置 qr_received=1。
 *   下游 remote_task 状态机检测到 qr_received 后读取并决定任务流程。
 */
static void pc_parse_qr(const uint8_t *buf)
{
    qr_put_order[0]  = buf[1];
    qr_put_order[1]  = buf[2];
    qr_put_order[2]  = buf[3];
    qr_pick_order[0] = buf[4];
    qr_pick_order[1] = buf[5];
    qr_pick_order[2] = buf[6];
    qr_received = 1;
}

/* ── pc_parse_ctrl — 通用控制帧解析（原料区/暂存区/归位区/叠料区共用） ──
 *
 *   帧格式: [HEAD] [CMD] [XH] [XL] [YH] [YL] [色] [TAIL]
 *   Byte 1   : 命令字 (0x03 移动 / 0x04 抓取 / 0x05 释放 / 0x06 降摄像头)
 *   Byte 2-3 : X 像素误差（大端 int16，带正负方向）
 *   Byte 4-5 : Y 像素误差（大端 int16，带正负方向）
 *   Byte 6   : 目标颜色 ID（1=红 2=绿 3=蓝）
 *
 *   处理流程：
 *     1. 解码 dx/dy/color
 *     2. 刷新 pc_frame_head/cmd/color/done 四个通用字段
 *     3. 按 cmd 分发：
 *        0x03 → 算轮圈数 + 置 pc_cmd_move_flag=1
 *        0x04/0x05/0x06 → 暂存标志，动作留空（TODO）
 *
 *   调用方只需检测 pc_frame_done 或 pc_cmd_move_flag 即可响应。
 */
static void pc_parse_ctrl(const uint8_t *buf)
{
    uint8_t cmd   = buf[1];
    int16_t dx    = be16_to_i16(&buf[2]);  /* X 像素误差（大端 → int16） */
    int16_t dy    = be16_to_i16(&buf[4]);  /* Y 像素误差 */
    uint8_t color = buf[6];               /* 目标颜色 ID */

    /* 通用帧信息 */
    pc_frame_head  = buf[0];
    pc_frame_cmd   = cmd;
    pc_frame_color = color;
    pc_frame_done  = 1;

    switch (cmd) {

    case PC_CMD_MOVE: {     /* 0x03 — 位置移动（大步或微调） */
        pc_cmd_dx = dx;
        pc_cmd_dy = dy;
        PC_Calc_WheelCircles(dx, dy,
                             &pc_target_circle_A,
                             &pc_target_circle_B,
                             &pc_target_circle_C,
                             &pc_target_circle_D);
        pc_cmd_move_flag = 1;
        break;
    }

    case PC_CMD_GRAB:       /* 0x04 — 下爪抓取 */
        pc_cmd_grip = 1;
        break;

    case PC_CMD_RELEASE:    /* 0x05 — 放下物料 */
        pc_cmd_grip = 2;
        break;

    case PC_CMD_CAM_DOWN:   /* 0x06 — 摄像头下降 (TODO: 升降机构控制) */
        break;

    default:
        break;
    }
}

/* ============================================================================
 * PC_Parse_Frame — 协议解析总入口
 * ============================================================================
 *
 * 调用方   pc_control_task (RTOS 任务, 10ms 周期轮询)
 * 参数     buf : 从 DMA 缓冲区快照出来的一帧原始数据
 *          len : 帧长度（字节数）
 *
 * 处理流程：
 *   1. 长度校验：非 8 字节直接丢弃（本协议全部为 8 字节定长帧）
 *   2. 取帧头(buf[0]) 和帧尾(buf[7])
 *   3. 按帧头 + 帧尾联合匹配分发到对应解析函数：
 *
 *       帧头    帧尾    子系统      解析函数
 *       ─────  ─────  ──────────  ────────────
 *       0xAB   0xAF   二维码扫描   pc_parse_qr()
 *       0xBB   0xBF   原料区抓取   pc_parse_ctrl()
 *       0xCB   0xCF   暂存区       pc_parse_ctrl()
 *       0xDC   0xDF   归位区放置   pc_parse_ctrl()
 *       0xEA   0xEF   归位区叠料   pc_parse_ctrl()
 *
 *   帧头帧尾不匹配 → 直接丢弃，不污染任何全局变量。
 * ============================================================================ */
void PC_Parse_Frame(const uint8_t *buf, uint16_t len)
{
    if (len != 8) return;       /* 仅处理 8 字节定长帧 */

    uint8_t head = buf[0];
    uint8_t tail = buf[7];

    switch (head) {

    case PC_HEAD_QR:            /* 0xAB — 二维码扫描 */
        if (tail == PC_TAIL_QR) pc_parse_qr(buf);
        break;

    case PC_HEAD_GRAB:          /* 0xBB — 原料区抓取 */
        if (tail == PC_TAIL_GRAB) pc_parse_ctrl(buf);
        break;

    case PC_HEAD_TEMP:          /* 0xCB — 暂存区 */
        if (tail == PC_TAIL_TEMP) pc_parse_ctrl(buf);
        break;

    case PC_HEAD_RETURN:        /* 0xDC — 归位区放置 */
        if (tail == PC_TAIL_RETURN) pc_parse_ctrl(buf);
        break;

    case PC_HEAD_STACK:         /* 0xEA — 归位区叠料 (TODO: 独立动作序列) */
        if (tail == PC_TAIL_STACK) pc_parse_ctrl(buf);
        break;

    default:                    /* 未知帧头 → 丢弃 */
        break;
    }
}
