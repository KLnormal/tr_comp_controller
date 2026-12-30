#include "controller/slidingmodec.h"

#include <algorithm>

using namespace controller;

smc::smc(smc_param param)
{
	set_param(param, 1000.0f);
}

// 清除输出和差分历史，保留控制参数和采样频率。
void smc::clear()
{
	output = 0.0f;
	target_ = target_last_ = target_dot_ = target_ddot_ = 0.0f;
	error_ = error_last_ = s_ = ds_ = 0.0f;
	has_target_ = has_target_dot_ = false;
}

// ctrl_freq 单位为 Hz。重新配置后从首帧开始差分，参数无效时禁止输出。
void smc::set_param(smc_param param, float ctrl_freq)
{
	clear();
	param_ = param;
	ctrl_freq_ = 0.0f;
	if (!std::isfinite(ctrl_freq) || ctrl_freq <= 0.0f ||
	    !std::isfinite(param.C) || param.C < 0.0f ||
	    !std::isfinite(param.K) || param.K < 0.0f ||
	    !std::isfinite(param.epsilon) || param.epsilon < 0.0f ||
	    !std::isfinite(param.error_eps) || param.error_eps < 0.0f ||
	    !std::isfinite(param.u_max) || param.u_max < 0.0f ||
	    !std::isfinite(param.J) || param.J <= 0.0f ||
	    !std::isfinite(param.q) || !std::isfinite(param.p) || param.q <= 0.0f || param.q >= param.p)
		return;

	ctrl_freq_ = ctrl_freq;
}

// 两阶导数分别选择输入或差分。位置差分需要两帧，速度差分需要两个有效速度样本。
float smc::smc_update(float target, float target_dot, float target_ddot, float ctrl_now, float ctrl_vel)
{
	if (ctrl_freq_ <= 0.0f || !std::isfinite(target) || !std::isfinite(target_dot) ||
	    !std::isfinite(target_ddot) || !std::isfinite(ctrl_now) || !std::isfinite(ctrl_vel))
	{
		clear();
		return output;
	}

	target_ = target;
	const float last_dot = target_dot_;
	target_dot_ = target_dot;
	if (target_dot == 0.0f && has_target_)
		target_dot_ = (target_ - target_last_) * ctrl_freq_;

	target_ddot_ = target_ddot;
	if (target_ddot == 0.0f && has_target_dot_)
		target_ddot_ = (target_dot_ - last_dot) * ctrl_freq_;

	// 死区内也更新历史，避免退出死区时把多周期的位移当成一帧。
	has_target_dot_ = target_dot != 0.0f || has_target_;
	has_target_ = true;
	target_last_ = target_;
	error_last_ = error_;
	error_ = ctrl_now - target_;
	const float error_dot = ctrl_vel - target_dot_;
	const float abs_error = std::abs(error_);
	if (abs_error < param_.error_eps)
	{
		s_ = ds_ = output = 0.0f;
		return output;
	}

	// 滑模面 s = e_dot + C*f(e)。小误差用线性面，避免在原点计算负指数幂。
	float surface_error = error_;
	float slope = 1.0f;
	if (abs_error >= 1.0f)
	{
		const float qp = param_.q / param_.p;
		const float magnitude = std::pow(abs_error, qp);
		surface_error = std::copysign(magnitude, error_);
		slope = qp * magnitude / abs_error;
	}

	s_ = error_dot + param_.C * surface_error;
	ds_ = -param_.epsilon * Sat(s_) - param_.K * s_;
	const float u = param_.J * (target_ddot_ + ds_ - param_.C * slope * error_dot);
	output = std::clamp(u, -param_.u_max, param_.u_max);
	return output;
}
