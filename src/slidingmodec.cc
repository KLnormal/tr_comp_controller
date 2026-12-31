#include "controller/slidingmodec.h"

#include <algorithm>
#include <numbers>

using namespace controller;

smc::smc(smc_param param)
{
	set_param(param, 1000.0f);
}

// 清除输出和差分历史，保留控制参数和采样频率。
void smc::clear()
{
	output = 0.0f;
	target_last_ = target_dot_ = 0.0f;
	s_ = ds_ = 0.0f;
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
	    !std::isfinite(param.error_gain) || param.error_gain < 0.0f || param.error_gain >= 8.0f ||
	    !std::isfinite(param.error_width) || param.error_width <= 0.0f ||
	    !std::isfinite(param.u_max) || param.u_max < 0.0f ||
	    !std::isfinite(param.J) || param.J <= 0.0f ||
	    !std::isfinite(param.q) || !std::isfinite(param.p) || param.q <= 0.0f || param.q >= param.p)
		return;

	ctrl_freq_ = ctrl_freq;
}

float smc::position_delta(float value, float reference) const
{
	const float delta = value - reference;
	constexpr float pi = std::numbers::pi_v<float>;
	if (!param_.wrap_angle || std::abs(delta) <= pi || !std::isfinite(delta)) return delta;
	return std::remainder(delta, 2.0f * pi);
}

float smc::smc_update(float target, float target_dot, float target_ddot, float ctrl_now, float ctrl_vel)
{
	return update_impl(target, target_dot, target_ddot, ctrl_now, ctrl_vel, true);
}

float smc::smc_update(float target, float target_dot, float ctrl_now, float ctrl_vel)
{
	const float target_ddot = has_target_dot_ ? (target_dot - target_dot_) * ctrl_freq_ : 0.0f;
	return update_impl(target, target_dot, target_ddot, ctrl_now, ctrl_vel, true);
}

float smc::smc_update(float target, float ctrl_now, float ctrl_vel)
{
	// 首帧只有位置，不能将补零的速度用于下一帧加速度差分。
	if (!has_target_) return update_impl(target, 0.0f, 0.0f, ctrl_now, ctrl_vel, false);
	return smc_update(target, position_delta(target, target_last_) * ctrl_freq_, ctrl_now, ctrl_vel);
}

float smc::update_impl(float target, float target_dot, float target_ddot,
                       float ctrl_now, float ctrl_vel, bool velocity_valid)
{
	if (!configured() || !std::isfinite(target) || !std::isfinite(target_dot) ||
	    !std::isfinite(target_ddot) || !std::isfinite(ctrl_now) || !std::isfinite(ctrl_vel))
	{
		clear();
		return output;
	}

	const float error = position_delta(ctrl_now, target);
	const float error_dot = ctrl_vel - target_dot;
	if (!std::isfinite(error) || !std::isfinite(error_dot))
	{
		clear();
		return output;
	}

	// 死区内也更新历史，避免退出死区时把多周期的位移当成一帧。
	target_last_ = target;
	target_dot_ = target_dot;
	has_target_ = true;
	has_target_dot_ = velocity_valid;
	const float abs_error = std::abs(error);
	if (abs_error < param_.error_eps)
	{
		s_ = ds_ = output = 0.0f;
		return output;
	}

	// 滑模面 s = e_dot + C*f(e)。小误差用线性面，避免在原点计算负指数幂。
	float surface_error = error;
	float slope = 1.0f;
	if (abs_error >= 1.0f)
	{
		const float qp = param_.q / param_.p;
		const float magnitude = std::pow(abs_error, qp);
		surface_error = std::copysign(magnitude, error);
		slope = qp * magnitude / abs_error;
	}

	if (param_.error_gain > 0.0f)
	{
		// 对原滑模面的位置项 x 做有理映射，按链式法则同步更新斜率。最小映射斜率为 1 - A/8。
		const float ratio = surface_error / param_.error_width;
		const float weight = 1.0f / (1.0f + ratio * ratio);
		const float extra = param_.error_gain * weight;
		surface_error *= 1.0f + extra;
		slope *= 1.0f + extra * (2.0f * weight - 1.0f);
	}

	s_ = error_dot + param_.C * surface_error;
	ds_ = -param_.epsilon * Sat(s_) - param_.K * s_;
	const float u = param_.J * (target_ddot + ds_ - param_.C * slope * error_dot);
	if (!std::isfinite(u))
	{
		clear();
		return output;
	}
	output = std::clamp(u, -param_.u_max, param_.u_max);
	return output;
}
