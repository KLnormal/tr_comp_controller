#include "controller/slidingmodec.h"

float smc::smc_update(float angle_target, float angle_now, float angle_vel)
{
	angle = angle_now;
	target = angle_target;
	ang_vel = angle_vel;
	float e_qp;
	float qp = q/p;

	// 先用上次的一阶差分计算速度误差。下方差分按采样点计算，未除以 dt 和 dt²。
	error = angle - target;
	float error_dot = ang_vel - target_dot;
	target_ddot = (target - target_last) - target_dot;
	target_dot = (target - target_last);

	// 死区只看位置。即使仍有速度也会撤掉控制量，并跳过 target_last 的更新。
	if (fabs(error) < error_eps)
	{
		output = 0;
		return 0;
	}

	// 终端滑模使用带符号幂 sign(e) * |e|^(q/p)。当前 ARM 工具链的 abs 会截断小数。
	if (error < 0)
		e_qp = -pow(abs(error), qp);
	else
		e_qp = pow(abs(error), qp);

	// e_qp / error 对应 |e|^(q/p - 1)，乘以 q/p 和误差变化率得到带符号幂的时间导数。
	s = error_dot + C * e_qp; //smc surface
	ds = -epsilon * Sat(s) - K * s;
	output = J * (target_ddot + ds - C * qp * error_dot * e_qp / (error) );

	// 小误差时用线性滑模覆盖上面的结果。阈值 1 与输入角度同单位，前面的除法仍会执行。
	if (abs(error) < 1)
	{
		error = angle  - target;

		s = error_dot + C * error; //smc surface
		output = J * (target_ddot - C * error_dot - epsilon * Sat(s) - K * s);
	}

	if (output > u_max)
		output = u_max;
	if (output < -u_max)
		output = -u_max;

	target_last = target;

	return output;
}
