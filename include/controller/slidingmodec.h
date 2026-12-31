#ifndef _SMC_H_
#define _SMC_H_

#include <cmath>
#include <cstdint>


namespace controller
{
	// 单轴角度滑模控制器。每个轴独立保存控制参数和目标历史。
	typedef struct
	{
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
		bool wrap_angle = false;  // 弧度制单圈控制，位置误差和位置差分均取最短角差
		float error_gain = 0.0f;  // 有理函数的附加增益 A，取 [0, 8)，零关闭放大
		float error_width = 1.0f; // 附加增益减半时的误差幅值，角度控制用 rad
	}smc_param;
	class smc{
	public:
		float output;     // 最近一次更新返回的限幅控制量

		// 默认按 1 kHz 差分。clear 保留配置，set_param 按新频率（Hz）重新开始采样。
		smc(smc_param param_);
		void clear();
		void set_param(smc_param param_, float ctrl_freq);
		bool configured() const { return ctrl_freq_ > 0.0f; }

		/**
		 * @brief 每个控制周期调用一次，误差按当前减目标计算。
		 * @note 显式传入的零导数有效。仅对省略的导数作后向差分，历史不足时用零。
		 * @param target 控制目标
		 * @param target_dot 目标一阶导
		 * @param target_ddot 目标二阶导
		 * @param ctrl_now 当前被控量
		 * @param ctrl_vel 当前被控量的一阶导
		 * @return 限幅到 [-u_max, u_max] 的控制量，电机协议换算由调用方完成
		 */
		float smc_update(float target, float target_dot, float target_ddot, float ctrl_now, float ctrl_vel);
		float smc_update(float target, float target_dot, float ctrl_now, float ctrl_vel);
		// 单圈模式下，相邻目标的实际转角应小于 π。
		float smc_update(float target, float ctrl_now, float ctrl_vel);

	private:
		float position_delta(float value, float reference) const;
		float update_impl(float target, float target_dot, float target_ddot,
		                  float ctrl_now, float ctrl_vel, bool velocity_valid);

		smc_param param_;
		bool has_target_;
		bool has_target_dot_;
		float ctrl_freq_;
		float target_dot_;   // 上一帧有效目标速度，来自外部输入或位置差分
		float target_last_;  // 上一帧目标，位置死区内也更新

		float s_;   // 滑模变量，零表示误差变化率满足期望的回正规律
		float ds_;  // 趋近律给出的滑模变量期望变化率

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
}
#endif
