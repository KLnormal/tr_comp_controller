#ifndef _SMC_H_
#define _SMC_H_

#include <cmath>
#include <cstdint>

// 单轴角度滑模控制器。每个轴独立保存目标历史，调参步骤见组件根目录 slidingmodec.md。
class smc{
public:
	float C;          // 滑模面系数，线性段中每单位位置误差对应的回正速度
	float K;          // 指数趋近增益，增大后对偏离滑模面的状态纠正更快
	float error_eps;  // 位置死区，与输入角度同单位，区内直接输出零
	float q;          // 终端滑模指数的分子
	float p;          // 终端滑模指数的分母，取 0 < q < p
	float u_max;      // 输出幅值上限，与 output 同单位
	float J;          // 角加速度到输出的比例，采用 SI 制并输出力矩时为转动惯量 (kg·m²)
	float angle;      // 本次角度反馈
	float ang_vel;    // 本次角速度反馈
	float epsilon;    // 饱和切换项的增益，过大时可能放大抖动

	float output;     // 最近一次更新返回的限幅控制量

	// 仅设置参数，构造函数未初始化差分历史。静态存储期对象的历史初值为零。
	smc(float C, float K, float error_eps, float q, float p, float u_max, float J, float epsilon):
	C(C), K(K), error_eps(error_eps), q(q), p(p), u_max(u_max), J(J), epsilon(epsilon) {
	};

	/**
	 * @brief 每个控制周期调用一次，误差按当前角度减目标角度计算。
	 * @param angle_target 目标角度，与反馈同单位、同零点，调用方处理跨圈连续性
	 * @param angle_now 当前角度，建议用 rad
	 * @param angle_vel 当前角速度，正方向与角度一致。目标差分未按周期换算，跟踪时须核对时间单位
	 * @return 限幅到 [-u_max, u_max] 的控制量，电机协议换算由调用方完成
	 */
	float smc_update(float angle_target, float angle_now, float angle_vel);

private:
	float target;
	float error;
	float error_last;
	float target_dot;   // 目标角度的一阶差分
	float target_ddot;  // 目标角度的二阶差分
	float target_last;  // 上次未进入位置死区时的目标角度

	float s;   // 滑模变量，零表示误差变化率满足期望的回正规律
	float ds;  // 终端滑模分支的趋近律，线性分支直接计算输出，不刷新此值

	// 将切换项限制在 [-1, 1]，在边界层内连续变化以减弱抖振。
	float Sat(float y) {
		if (fabs(y) <= 1)
			return y;
		else
			return Signal(y);
	}

	int8_t Signal(float y) {
		if (y > 0)
			return 1;
		else if (y == 0)
			return 0;
		else
			return -1;
	}
};
#endif
