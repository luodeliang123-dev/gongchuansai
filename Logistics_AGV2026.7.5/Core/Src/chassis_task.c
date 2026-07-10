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
#include <stdlib.h>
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
	 *   如果 Chassis_TurnRelativeStart(90) 实际往反方向转，就改成 -1。
	 */
	#define CHASSIS_LINE_SEG_CIRCLE      0.5     /* 每段直线电机圈数 */
	#define CHASSIS_VW_MIX_KP            0.5f    /* PID P 增益 */
	#define CHASSIS_VW_MIX_KI            0.02f   /* PID I 增益 */
	#define CHASSIS_VW_MIX_KD            0.1f    /* PID D 增益 */
	#define CHASSIS_VW_MIX_MAX           10      /* Vw 混合上限 */
	#define CHASSIS_YAW_FALLBACK_DEG     30.0f   /* 兜底阈值：超此值切原地自转 */
	#define CHASSIS_TURN_FINISH_DEG      5.0f    /* 转向完成阈值 */
	#define CHASSIS_TURN_FIXED_CIRCLE    0.08    /* 每次原地修正圈数 */
	#define CHASSIS_TURN_SPEED           10      /* 转向速度 */
	#define CHASSIS_TURN_DIR             1       /* 转向方向 */

static double TargetA, TargetB, TargetC, TargetD;
static double Car_H = 2;     /* 轴距，单位 dm */
static double Car_W = 1.83;  /* 轮距，单位 dm */

static int32_t last_Vx = 0x7FFFFFFF, last_Vy = 0x7FFFFFFF, last_Vw = 0x7FFFFFFF; /* 普通 Remote_Chassis_Route 模式下，用来判断 Vx/Vy/Vw 是否变化 */
static double last_Circle = 0.0; /* 普通 Remote_Chassis_Route 模式下，用来判断目标圈数是否变化 */

uint8_t motor_down = 0; /* 底盘段动作到位标志：chassis_task 收到被选中电机的到位反馈后置 1，上层或状态机处理后清 0 */

void Move_Transfrom(double Vx, double Vy, double Vw);

/*
 * 底盘动作状态机。
 * 直线行走时每段混入 PID 算出的 Vw 主动修正偏航，
 * 偏差超兜底阈值才走原地自转。不再需要单独的查偏航状态。
 */
typedef enum
{
	CHASSIS_ACT_IDLE = 0,       /* 空闲，没有动作 */
	CHASSIS_ACT_LINE_SEND,      /* 发送一小段直线位置命令（含 PID Vw 混合） */
	CHASSIS_ACT_LINE_WAIT,      /* 等这一小段直线到位 */
	CHASSIS_ACT_TURN_SEND,      /* 发送一小段原地转向命令（兜底用） */
	CHASSIS_ACT_TURN_WAIT,      /* 等这一小段转向到位 */
	CHASSIS_ACT_DONE            /* 动作完成，等待上层读取完成标志 */
} ChassisActionState;

/*
 * 转向动作结束后要去哪里。
 * 如果是路线里单独要求转 90 度，转完就是 DONE。
 * 如果是直线走歪后的修正，转完要回到 LINE_SEND，继续走剩余直线。
 */
typedef enum
{
	CHASSIS_AFTER_TURN_DONE = 0,      /* 转向完成后直接结束整个动作 */
	CHASSIS_AFTER_TURN_LINE_SEND      /* 转向完成后回到直线发送状态，继续走剩余直线 */
} ChassisAfterTurn;

/*
 * 一个底盘动作的运行数据。
 * line_remain_circle 用来记还剩多少圈没走，所以把 20 圈拆成 0.1 圈一段也不会丢总距离。
 * line_yaw_ref 是直线开始时锁定的航向，后续每段走完都用它判断偏没偏。
 * turn_target_yaw 是当前需要转到的目标角度，可以是转 90 度目标，也可以是直线修正目标。
 */
typedef struct
{
	uint8_t active;                 /* 动作运行标志：1=当前有底盘动作正在执行，0=空闲 */
	uint8_t done;                   /* 动作完成标志：1=动作已完成，remote_task 可据此切换到下一状态 */
	ChassisActionState state;       /* 当前状态机状态：直线（含 PID）→ 等待 → 或兜底转向 */
	ChassisAfterTurn after_turn;    /* 转向后的去向：独立转向则 DONE，直线纠偏则回 LINE_SEND */

	int32_t line_vx;                /* 直线动作的 Vx 速度，由 Chassis_MoveHoldYawStart() 传入 */
	int32_t line_vy;                /* 直线动作的 Vy 速度，由 Chassis_MoveHoldYawStart() 传入 */
	double line_remain_circle;      /* 直线动作剩余圈数，每发出一小段就扣掉对应圈数 */
	float line_yaw_ref;             /* 直线动作锁定航向，启动直线时等于当前 Yaw */

	float turn_target_yaw;          /* 当前转向目标角度，可能是独立转向目标，也可能是直线纠偏目标 */
	float pid_integral;             /* PID 积分累加器：跨段累积偏航误差 */
	float pid_last_error;           /* PID 上一次误差：用于微分项 */
} ChassisAction;

static ChassisAction chassis_action = {0}; /* 底盘动作上下文，所有动作标志和目标都存在这里 */
static float chassis_reference_yaw = 0.0f;  /* 场坐标系参考 Yaw：首次转向时惰性捕获，一个上电周期只记一次 */
static uint8_t chassis_ref_captured = 0;   /* 场参考已捕获标志：0=未捕获，1=已捕获，防止重复覆盖 */

static void Motor_Read(int32_t spd1, int32_t spd2, int32_t spd3, int32_t spd4, double circle);
static void Chassis_ActionProcess(void);
static void Chassis_SendPositionCmd(int32_t vx, int32_t vy, int32_t vw, double circle);

/* 把角度限制到 0~360，避免目标角度超过一圈 */
static float Chassis_YawNorm(float yaw)
{
	while (yaw >= 360.0f) yaw -= 360.0f;
	while (yaw < 0.0f) yaw += 360.0f;
	return yaw;
}

/*
 * 计算最短角度误差，返回范围是 -180~180。
 * 例如 target=358，current=2，普通相减是 356，但实际只需要往负方向转 4 度。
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

static float Chassis_ClampF(float x, float min_value, float max_value)
{
	if (x < min_value) return min_value;
	if (x > max_value) return max_value;
	return x;
}

void Chassis_MoveHoldYawStart(int32_t vx, int32_t vy, double total_circle)
{
	/*
	 * 启动“保持当前航向直走”动作。
	 * vx/vy 是直线速度，total_circle 是总共要走的电机圈数。
	 * 这里只保存总目标，不会马上一次发完；真正发命令在 Chassis_ActionProcess() 里分段执行。
	 */
	chassis_action.active = 1;
	chassis_action.done = 0;
	chassis_action.state = CHASSIS_ACT_LINE_SEND;
	chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;

	chassis_action.line_vx = vx;
	chassis_action.line_vy = vy;
	chassis_action.line_remain_circle = total_circle;
	chassis_action.line_yaw_ref = Yaw;
	chassis_action.turn_target_yaw = Yaw;

	chassis_action.pid_integral   = 0.0f;  /* PID 积分清零，新动作重新开始 */
	chassis_action.pid_last_error = 0.0f;

	motor_down = 0;
	motor_in_pos = 0;
}

void Chassis_TurnToYawStart(float target_yaw)
{
	/*
	 * 启动“转到指定绝对 Yaw 角”的动作。
	 * 例如当前 Yaw 是 30，target_yaw 是 120，就是转到 120 度。
	 */
	chassis_action.active = 1;
	chassis_action.done = 0;
	chassis_action.state = CHASSIS_ACT_TURN_SEND;
	chassis_action.after_turn = CHASSIS_AFTER_TURN_DONE;
	chassis_action.turn_target_yaw = Chassis_YawNorm(target_yaw);

	motor_down = 0;
	motor_in_pos = 0;
}

void Chassis_TurnRelativeStart(float delta_yaw)
{
	/*
	 * 启动”转到场坐标系目标方向”的动作。
	 *
	 * 场坐标系：以本函数首次被调用时的 IMU Yaw 角为原点（chassis_reference_yaw），
	 * 此后所有 delta_yaw 都是相对于这个原点的偏移量。
	 *
	 * 例如：上电后首次调用 Chassis_TurnRelativeStart(90.0f) 时，当前 Yaw=42°，
	 * 则 chassis_reference_yaw 被惰性捕获为 42°，目标角 = 42+90 = 132°。
	 * 如果底盘走歪到了 Yaw=47°，再次调用 Chassis_TurnRelativeStart(90.0f)，
	 * 目标角仍然是 132°（而非 47+90=137°），直线偏航误差不会被带入转向。
	 *
	 * 参数 delta_yaw：场坐标系下的目标方向偏移角，单位：度。
	 * 如果实际转向方向反了，把文件顶部的 CHASSIS_TURN_DIR 改为 -1。
	 */
	if (!chassis_ref_captured)
	{
		/*
		 * 惰性捕获场坐标系原点：只在首次调用时执行。
		 * 此时 remote_task 已运行多轮，IMU_task 必定已输出稳定 Yaw 值，
		 * 不会像 chassic_task 刚启动时那样抓到 0。
		 */
		chassis_reference_yaw = Yaw;
		chassis_ref_captured = 1;         /* 锁住标志，同一上电周期内不再覆盖 */
	}
	Chassis_TurnToYawStart(Chassis_YawNorm(chassis_reference_yaw + delta_yaw));
}

void Chassis_ActionStop(void)
{
	chassis_action.active = 0;
	chassis_action.done = 0;
	chassis_action.state = CHASSIS_ACT_IDLE;
	motor_down = 0;
	motor_in_pos = 0;
}

uint8_t Chassis_ActionBusy(void)
{
	return chassis_action.active;
}

uint8_t Chassis_ActionDone(void)
{
	return chassis_action.done;
}

void chassic_task(void *argument)
{
	while (1)
	{
		Motor_Feedback_Poll();
		if (motor_fb_done)
		{
			if (motor_in_pos == 1)
			{
				motor_down = 1;
				motor_in_pos = 0;
			}
			motor_fb_done = 0;
		}

		if (chassis_action.active)
		{
			Chassis_ActionProcess();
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
	/* 动作完成后给上层 remote_task 一个完成标志 */
	chassis_action.active = 0;
	chassis_action.done = 1;
	chassis_action.state = CHASSIS_ACT_DONE;
	motor_down = 1;
}

static void Chassis_ActionProcess(void)
{
	switch (chassis_action.state)
	{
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
			chassis_action.after_turn = CHASSIS_AFTER_TURN_LINE_SEND;
			chassis_action.state = CHASSIS_ACT_TURN_SEND;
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
		if (motor_down)
		{
			motor_down = 0;
			chassis_action.state = CHASSIS_ACT_LINE_SEND;
		}
		break;

	case CHASSIS_ACT_TURN_SEND:
	{
		float yaw_err = Chassis_YawError(chassis_action.turn_target_yaw, Yaw);
		int32_t vw;

		if (Chassis_AbsF(yaw_err) <= CHASSIS_TURN_FINISH_DEG)
		{
			if (chassis_action.after_turn == CHASSIS_AFTER_TURN_LINE_SEND)
			{
				chassis_action.state = CHASSIS_ACT_LINE_SEND;
			}
			else
			{
				Chassis_ActionFinish();
			}
			break;
		}

		vw = (yaw_err > 0.0f) ? CHASSIS_TURN_SPEED : -CHASSIS_TURN_SPEED;
		vw *= CHASSIS_TURN_DIR;

		Chassis_SendPositionCmd(0, 0, vw, CHASSIS_TURN_FIXED_CIRCLE);
		chassis_action.state = CHASSIS_ACT_TURN_WAIT;
		break;
	}

	case CHASSIS_ACT_TURN_WAIT:
		if (motor_down)
		{
			motor_down = 0;
			if (chassis_action.after_turn == CHASSIS_AFTER_TURN_LINE_SEND)
			{
				/* 原地纠偏完成后清 PID 积分，直线重新开始 */
				chassis_action.pid_integral   = 0.0f;
				chassis_action.pid_last_error = 0.0f;
				chassis_action.state = CHASSIS_ACT_LINE_SEND;
			}
			else
			{
				chassis_action.state = CHASSIS_ACT_TURN_SEND;
			}
		}
		break;

	default:
		chassis_action.active = 0;
		chassis_action.state = CHASSIS_ACT_IDLE;
		break;
	}
}

static void Chassis_SendPositionCmd(int32_t vx, int32_t vy, int32_t vw, double circle)
{
	/*
	 * 统一发送底盘位置命令。
	 * 输入仍然是底盘速度 Vx/Vy/Vw 和这次要走的圈数 circle。
	 * Move_Transfrom() 会把底盘速度换算成四个轮子的速度。
	 */
	Move_Transfrom(vx, vy, vw);

	motor_down = 0;
	motor_in_pos = 0;

//	Moto_SpeedSet(-TargetA, -TargetB, -TargetC, -TargetD, circle, ZDT_Chassis_SET);
	
	
	for (uint8_t i = 1; i <= 4; i++) {
		switch (i) {
			case 1: {
				Moto_Speed_Set_new(i, -TargetA, 0, circle, ZDT_Chassis_SET);
				osDelay(5);
			} break;
			case 2: {
				Moto_Speed_Set_new(i, -TargetB, 0, circle, ZDT_Chassis_SET);
				osDelay(5);
			} break;
			case 3: {
				Moto_Speed_Set_new(i, -TargetC, 0, circle, ZDT_Chassis_SET);
				osDelay(5);
				break;
			}
			case 4: {
				Moto_Speed_Set_new(i, -TargetD, 0, circle, ZDT_Chassis_SET);
				osDelay(5);
				break;
			}
		}
	}
	/*
	 * 只开启一个电机的到位反馈。
	 * 选择速度绝对值最小且不为 0 的电机，因为同样圈数下它耗时最长。
	 * 这样避免四个电机同时回传造成串口阻塞或状态锁死。
	 */
//	Motor_Read(-TargetA, -TargetB, -TargetC, -TargetD, circle);

	/* 先发位置参数，再发同步运行命令 */
//	Motor_Chassis_Send(ZDT_Chassis_SET, ZDT_Chassis_BUFF_SIZE);
	osDelay(5);
	Moto_Chassis_Run();
}

/* 找出预计耗时最长的电机，只让它回到位反馈 */
static void Motor_Read(int32_t spd1, int32_t spd2, int32_t spd3, int32_t spd4, double circle)
{
	uint8_t slow_id = 0;
	int32_t min_spd = 0x7FFFFFFF;
	int32_t spd_abs[4];
	uint8_t i;

	(void)circle;

	/*
	 * 同样 circle 圈数下，速度越小，理论耗时越长。
	 * 所以只让“非零速度里最慢的那个电机”回到位反馈。
	 * 这样既能代表这一段基本完成，又避免四个电机一起回传造成串口拥堵。
	 */
	spd_abs[0] = abs(spd1);
	spd_abs[1] = abs(spd2);
	spd_abs[2] = abs(spd3);
	spd_abs[3] = abs(spd4);

	for (i = 0; i < 4; i++)
	{
		if (spd_abs[i] > 0 && spd_abs[i] < min_spd)
		{
			min_spd = spd_abs[i];
			slow_id = i + 1;
		}
	}

	/* 如果四个速度都是 0，就默认问 1 号电机，避免上一次的回传开关残留 */
	if (slow_id == 0)
	{
		slow_id = 1;
	}

	Moto_DownAsk(slow_id, ZDT_Chassis_SET);
}
