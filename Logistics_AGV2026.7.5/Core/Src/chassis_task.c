#include "chassis_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "Motor.h"
#include "bsp_vofa.h"
#include "remote.h"
#include "remote_task.h"
#include "IMU_task.h"
#include "PC_rx.h"

	/*
	 * ==================== 底盘动作参数 ====================
	 * 这些参数是调车时最常改的地方。
	 *
	 * CHASSIS_LINE_SEG_CIRCLE:
	 *   直线保持航向时，每次只走多少圈（电机圈数）。越小越准，但停顿越明显。
	 *
	 * CHASSIS_VW_MIX_KP / KI / KD:
	 *   直线行走时 PID 混入 Vw 修正偏航的增益。
	 *   P 项 = Kp × 当前偏航偏差（°）
	 *   I 项 = Ki × 偏差积分（消除持续偏置）
	 *   D 项 = Kd × 偏差变化量（抑制振荡）
	 *   Vw = P + I + D，限幅 ±CHASSIS_VW_MIX_MAX
	 *
	 * CHASSIS_VW_MIX_MAX:
	 *   PID 输出 Vw 的上限/下限，防止急转弯。
	 *
	 * CHASSIS_YAW_FALLBACK_DEG:
	 *   兜底阈值：偏航偏差超过此值放弃 PID，切回原地自转修正。
	 *
	 * CHASSIS_TURN_FINISH_DEG:
	 *   原地转向完成阈值（度）：当前 Yaw 与目标角偏差小于此值即认为转向完成。
	 *
	 * CHASSIS_TURN_FIXED_CIRCLE:
	 *   每次原地修正固定转多少圈，不依赖角度标定。
	 *
	 * CHASSIS_TURN_SPEED:
	 *   原地转向时底盘 Vw 速度。调大转得快但可能过冲，调小转得稳。
	 *
	 * CHASSIS_TURN_DIR:
	 *   转向方向修正：1 = 正向，-1 = 反向。
	 *   如果 Chassis_Turn(90) 实际往反方向转，就改成 -1。
	 */
	#define CHASSIS_LINE_SEG_CIRCLE      0.5     /* 每段直线电机圈数 */
	#define CHASSIS_VW_MIX_KP            2.0f    /* PID P 增益 */
	#define CHASSIS_VW_MIX_KI            0.0f   /* PID I 增益 */
	#define CHASSIS_VW_MIX_KD            0.0f    /* PID D 增益 */
	#define CHASSIS_VW_MIX_MAX           10      /* Vw 混合上限 */
	#define CHASSIS_YAW_FALLBACK_DEG     30.0f   /* 兜底阈值：超此值切原地自转 */
	#define CHASSIS_TURN_FINISH_DEG      5.0f    /* 转向完成阈值 */
	#define CHASSIS_TURN_FIXED_CIRCLE    0.08    /* 每次原地修正圈数 */
	#define CHASSIS_TURN_SPEED           10      /* 转向速度 */
	#define CHASSIS_TURN_DIR             -1       /* 转向方向 */

static double TargetA, TargetB, TargetC, TargetD;
static double Car_H = 2;     /* 轴距，单位 dm */
static double Car_W = 1.83;  /* 轮距，单位 dm */

static int32_t last_Vx = 0x7FFFFFFF, last_Vy = 0x7FFFFFFF, last_Vw = 0x7FFFFFFF; /* 普通 Remote_Chassis_Route 模式下，用来判断 Vx/Vy/Vw 是否变化 */
static double last_Circle = 0.0; /* 普通 Remote_Chassis_Route 模式下，用来判断目标圈数是否变化 */

void Move_Transfrom(double Vx, double Vy, double Vw);

/*
 * 底盘动作状态机。
 * 直线行走时每段混入 PID 算出的 Vw 主动修正偏航，
 * 偏差超兜底阈值才走原地自转。不再需要单独的查偏航状态。
 */
typedef enum
{
	CHASSIS_ACT_IDLE = 0,       /* 空闲，没有动作 */
	CHASSIS_ACT_LINE_PREPARE,   /* 等待 IMU 零点有效后准备直线航向 */
	CHASSIS_ACT_LINE_SEND,      /* 发送一小段直线位置命令（含 PID Vw 混合） */
	CHASSIS_ACT_LINE_WAIT,      /* 等这一小段直线到位 */
	CHASSIS_ACT_RECOVER_SEND,   /* 发送一小段直线纠偏转向命令 */
	CHASSIS_ACT_RECOVER_WAIT,   /* 等这一小段纠偏转向到位 */
	CHASSIS_ACT_TURN_PREPARE,   /* 等待 IMU 零点有效后准备累计转向目标 */
	CHASSIS_ACT_TURN_SEND,      /* 发送一小段独立原地转向命令 */
	CHASSIS_ACT_TURN_WAIT,      /* 等这一小段独立转向到位 */
	CHASSIS_ACT_DONE            /* 动作完成，等待上层读取完成标志 */
} ChassisActionState;

/*
 * 一个底盘动作的运行数据。
 * line_remain_circle 用来记还剩多少圈没走，所以把 20 圈拆成 0.1 圈一段也不会丢总距离。
 * line_yaw_ref 是直线开始时锁定的航向，后续每段走完都用它判断偏没偏。
 * turn_target_yaw 是当前需要转到的目标角度，可以是转 90 度目标，也可以是直线修正目标。
 */
typedef struct
{
	ChassisActionState state;       /* 当前动作状态，也是运行/完成状态的唯一来源 */
	int32_t line_vx;                /* 直线动作的 Vx 速度，由 Chassis_Move() 传入 */
	int32_t line_vy;                /* 直线动作的 Vy 速度，由 Chassis_Move() 传入 */
	double line_remain_circle;      /* 直线动作剩余圈数，每发出一小段就扣掉对应圈数 */
	float line_yaw_ref;             /* 直线动作锁定航向，启动直线时等于当前 Yaw */

	float turn_target_yaw;          /* 当前转向目标角度，可能是独立转向目标，也可能是直线纠偏目标 */
	float pid_integral;             /* PID 积分累加器：跨段累积偏航误差 */
	float pid_last_error;           /* PID 上一次误差：用于微分项 */
} ChassisAction;

ChassisAction chassis_action = {0}; /* 底盘动作上下文：状态、目标和 PID 数据集中保存在这里 */
static float target_relative_yaw = 0.0f;   /* 相对上电零点的累计目标角 */

static void Chassis_ActionProcess(uint8_t position_reached);
static void Chassis_SendPositionCmd(int32_t vx, int32_t vy, int32_t vw, double circle);
static uint8_t Chassis_ActionActive(void);

/* 把角度限制到 0~360，避免目标角度超过一圈 */
static float Chassis_YawNorm(float yaw)
{
	while (yaw >= 360.0f) yaw -= 360.0f;
	while (yaw < 0.0f) yaw += 360.0f;
	return yaw;
}

/*
 *  计算最短角度误差，返回范围是 -180~180。
 
* 例如0.0 target=358，current=2，普通相减是 356，但实际只需要往负方向转 4 度。
 */
static float Chassis_YawError(float target, float current)
{
	float err = target - current;
	while (err > 180.0f) err -= 360.0f;
	while (err < -180.0f) err += 360.0f;
	return err;
}

static float Chassis_AbsF(float x)
{
	return (x >= 0.0f) ? x : -x;
}

void Chassis_Move(int32_t vx, int32_t vy, double total_circle)
{
	/*
	 * 启动或抢占“保持当前航向直走”动作。
	 * vx/vy 是直线速度，total_circle 是总共要走的电机圈数。
	 * 这里只保存总目标，真正发命令在 Chassis_ActionProcess() 里分段执行。
	 */
	chassis_action.state = CHASSIS_ACT_LINE_PREPARE;

	chassis_action.line_vx = vx;
	chassis_action.line_vy = vy;
	chassis_action.line_remain_circle = total_circle;

	chassis_action.pid_integral   = 0.0f;  /* PID 积分清零，新动作重新开始 */
	chassis_action.pid_last_error = 0.0f;

	motor_fb_done = 0;
	motor_in_pos = 0;
}

void Chassis_Turn(float delta_yaw)
{
	/*
	 * 启动或抢占累计转向动作。
	 * 上电方向为逻辑 0 度，每次调用都在上一次目标角上累加。
	 */
	target_relative_yaw = Chassis_YawNorm(target_relative_yaw + delta_yaw);
	chassis_action.state = CHASSIS_ACT_TURN_PREPARE;

	motor_fb_done = 0;
	motor_in_pos = 0;
}

uint8_t Chassis_Done(void)
{
	if (chassis_action.state != CHASSIS_ACT_DONE)
	{
		return 0;
	}

	/* 完成事件只交给上层一次，防止后续状态重复切换。 */
	chassis_action.state = CHASSIS_ACT_IDLE;
	return 1;
}

static uint8_t Chassis_ActionActive(void)
{
	return chassis_action.state != CHASSIS_ACT_IDLE &&
	       chassis_action.state != CHASSIS_ACT_DONE;
}

void chassic_task(void *argument)
{
	while (1)
	{
		uint8_t position_reached = 0;

		Motor_Feedback_Poll();
		if (motor_fb_done)
		{
			position_reached = (motor_in_pos == 1);
			motor_in_pos = 0;
			motor_fb_done = 0;
		}

		if (Chassis_ActionActive())
		{
			Chassis_ActionProcess(position_reached);
			osDelay(5);
			continue;
		}

		/* 兼容原来的 Remote_Chassis_Route()：有新速度/圈数时，仍然按原方式发一段位置命令 */
		if (SetVx != last_Vx || SetVy != last_Vy || SetVw != last_Vw || Set_Chassis_Circle != last_Circle)
		{
			last_Vx = SetVx;
			last_Vy = SetVy;
			last_Vw = SetVw;
			last_Circle = Set_Chassis_Circle;

			Chassis_SendPositionCmd(SetVx, SetVy, SetVw, Set_Chassis_Circle);
		}

		osDelay(5);
	}
}

void Moto_Init(void)
{
	osThreadAttr_t Motor_attr = {
		.name = "Motor",
		.stack_size = 512 * 4,
		.priority = osPriorityLow
	};
	osThreadNew(chassic_task, NULL, &Motor_attr);
}

void Move_Transfrom(double Vx, double Vy, double Vw)
{
	TargetA = Vx + Vy + Vw * (Car_H / 2 + Car_W / 2);
	TargetB = -(Vx - Vy - Vw * (Car_H / 2 + Car_W / 2));
	TargetC = -(Vx + Vy - Vw * (Car_H / 2 + Car_W / 2));
	TargetD = Vx - Vy + Vw * (Car_H / 2 + Car_W / 2);
}

static void Chassis_ActionFinish(void)
{
	chassis_action.state = CHASSIS_ACT_DONE;
}

static void Chassis_ActionProcess(uint8_t position_reached)
{
	switch (chassis_action.state)
	{
	case CHASSIS_ACT_LINE_PREPARE:
		if (imu_ready)
		{
			chassis_action.line_yaw_ref = Yaw;
			chassis_action.turn_target_yaw = Yaw;
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
		}
		break;

	case CHASSIS_ACT_LINE_SEND:
	{
		double seg_circle;
		float yaw_err;
		float pid_out;
		int32_t vw_mix;

		if (chassis_action.line_remain_circle <= 0.0001)
		{
			Chassis_ActionFinish();
			break;
		}

		/* 每段发命令前算一次偏航误差，决定用 PID 混 Vw 还是兜底原地转 */
		yaw_err = Chassis_YawError(chassis_action.line_yaw_ref, Yaw);

		if (Chassis_AbsF(yaw_err) > CHASSIS_YAW_FALLBACK_DEG)
		{
			/* 偏差超兜底阈值 → 放弃 PID，切原地自转兜底 */
			chassis_action.pid_integral   = 0.0f;
			chassis_action.pid_last_error = 0.0f;
			chassis_action.turn_target_yaw = chassis_action.line_yaw_ref;
			chassis_action.state = CHASSIS_ACT_RECOVER_SEND;
			break;
		}

		/* PID: Vw = Kp*err + Ki*∫err + Kd*(err - last_err) */
		chassis_action.pid_integral += yaw_err;
		pid_out = CHASSIS_VW_MIX_KP * yaw_err
		        + CHASSIS_VW_MIX_KI * chassis_action.pid_integral
		        + CHASSIS_VW_MIX_KD * (yaw_err - chassis_action.pid_last_error);
		chassis_action.pid_last_error = yaw_err;

		/* 限幅 → 转整型，正偏差 Vw 正 */
		if      (pid_out >  CHASSIS_VW_MIX_MAX) vw_mix =  CHASSIS_VW_MIX_MAX;
		else if (pid_out < -CHASSIS_VW_MIX_MAX) vw_mix = -CHASSIS_VW_MIX_MAX;
		else                                     vw_mix = (int32_t)pid_out;

		seg_circle = chassis_action.line_remain_circle;
		if (seg_circle > CHASSIS_LINE_SEG_CIRCLE)
			seg_circle = CHASSIS_LINE_SEG_CIRCLE;

		Chassis_SendPositionCmd(chassis_action.line_vx, chassis_action.line_vy, vw_mix, seg_circle);

		chassis_action.line_remain_circle -= seg_circle;
		chassis_action.state = CHASSIS_ACT_LINE_WAIT;
		break;
	}

	case CHASSIS_ACT_LINE_WAIT:
		/* 到位后直接走下一段，偏航已在 LINE_SEND 用 PID 处理 */
		if (position_reached)
		{
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
		}
		break;

	case CHASSIS_ACT_RECOVER_SEND:
	{
		float yaw_err = Chassis_YawError(chassis_action.turn_target_yaw, Yaw);
		int32_t vw;

		if (Chassis_AbsF(yaw_err) <= CHASSIS_TURN_FINISH_DEG)
		{
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
			break;
		}

		vw = (yaw_err > 0.0f) ? CHASSIS_TURN_SPEED : -CHASSIS_TURN_SPEED;
		vw *= CHASSIS_TURN_DIR;

		Chassis_SendPositionCmd(0, 0, vw, CHASSIS_TURN_FIXED_CIRCLE);
		chassis_action.state = CHASSIS_ACT_RECOVER_WAIT;
		break;
	}

	case CHASSIS_ACT_RECOVER_WAIT:
		if (position_reached)
		{
			/* 原地纠偏完成后清 PID 积分，直线重新开始 */
			chassis_action.pid_integral   = 0.0f;
			chassis_action.pid_last_error = 0.0f;
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
		}
		break;

	case CHASSIS_ACT_TURN_PREPARE:
		if (imu_ready)
		{
			chassis_action.turn_target_yaw =
				Chassis_YawNorm(Yaw_Zero + target_relative_yaw);
			chassis_action.state = CHASSIS_ACT_TURN_SEND;
		}
		break;

	case CHASSIS_ACT_TURN_SEND:
	{
		float yaw_err = Chassis_YawError(chassis_action.turn_target_yaw, Yaw);
		int32_t vw;

		if (Chassis_AbsF(yaw_err) <= CHASSIS_TURN_FINISH_DEG)
		{
			Chassis_ActionFinish();
			break;
		}

		vw = (yaw_err > 0.0f) ? CHASSIS_TURN_SPEED : -CHASSIS_TURN_SPEED;
		vw *= CHASSIS_TURN_DIR;

		Chassis_SendPositionCmd(0, 0, vw, CHASSIS_TURN_FIXED_CIRCLE);
		chassis_action.state = CHASSIS_ACT_TURN_WAIT;
		break;
	}

	case CHASSIS_ACT_TURN_WAIT:
		if (position_reached)
		{
			chassis_action.state = CHASSIS_ACT_TURN_SEND;
		}
		break;

	default:
		chassis_action.state = CHASSIS_ACT_IDLE;
		break;
	}
}

static void Chassis_SendPositionCmd(int32_t vx, int32_t vy, int32_t vw, double circle)
{
	double target_speed[4];
	uint8_t i;

	/*
	 * 统一发送底盘位置命令。
	 * 输入仍然是底盘速度 Vx/Vy/Vw 和这次要走的圈数 circle。
	 * Move_Transfrom() 会把底盘速度换算成四个轮子的速度。
	 */
	Move_Transfrom(vx, vy, vw);

	motor_fb_done = 0;
	motor_in_pos = 0;

	target_speed[0] = -TargetA;
	target_speed[1] = -TargetB;
	target_speed[2] = -TargetC;
	target_speed[3] = -TargetD;

	for (i = 0; i < 4; i++)
	{
		Moto_Speed_Set_new(i + 1, (int32_t)target_speed[i], 0,
		                   circle, ZDT_Chassis_SET);
		osDelay(5);
	}

	osDelay(5);
	Moto_Chassis_Run();
}
