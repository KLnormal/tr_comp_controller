/*!
 *  @brief Simple PID controller
 *  @author tiny_fish
 *  @date 2025-11-27
 */

#pragma once

#include <algorithm>
#include <cmath>

#if __has_include("bsp/def.h")
#include "bsp/def.h"
#else
#include <cassert>
#ifndef BSP_ASSERT
#define BSP_ASSERT(expr) assert(expr)
#endif
#endif

namespace controller {
    class pid {
    public:
        typedef struct { float kp, ki, kd, int_limit, out_limit; } pid_para_t;
        pid() = default;
        ~pid() = default;

        void clear() {
            last_current = i_out = 0;
            has_prev_ = false;
        }

        void init(const pid_para_t &para) {
            BSP_ASSERT(std::isfinite(para.kp) && std::isfinite(para.ki) && std::isfinite(para.kd) &&
                std::isfinite(para.int_limit) && std::isfinite(para.out_limit) &&
                para.int_limit >= 0 && para.out_limit >= 0);
            para_ = para;
            clear();
        }

        void init(const float &kp, const float &ki, const float &kd, const float &int_limit, const float &out_limit) {
            init(pid_para_t {
                .kp = kp,
                .ki = ki,
                .kd = kd,
                .int_limit = int_limit,
                .out_limit = out_limit
            });
        }

        explicit pid(const pid_para_t &para) {
            init(para);
        }

        pid(const float &kp, const float &ki, const float &kd, const float &int_limit, const float &out_limit) {
            init(kp, ki, kd, int_limit, out_limit);
        }

        /// @param current 当前值
        /// @param target  目标值
        /// @param dt      时间步长（秒），默认 1.0 保持与旧代码兼容。
        ///                若显式传 dt，ki/kd 应配置为「每秒」增益。
        /// @note 采用微分先行，目标值变化不参与微分。初始化或 clear() 后首个有效样本的微分项为 0。
        ///       输入非有限值或 dt 非正时，调用 clear() 并返回 0。
        float update(const float &current, const float &target, float dt = 1.0f) {
            if (!std::isfinite(current) || !std::isfinite(target) || !std::isfinite(dt) || dt <= 0.0f) {
                clear();
                return 0.0f;
            }
            const float err = target - current;
            const float p_out = para_.kp * err;
            i_out += para_.ki * err * dt;
            const float d_out = has_prev_ ? para_.kd * (last_current - current) / dt : 0.0f;
            last_current = current;
            has_prev_ = true;
            if (!std::isfinite(i_out)) {
                clear();
                return 0.0f;
            }
            i_out = std::clamp(i_out, -para_.int_limit, para_.int_limit);
            const float out = p_out + i_out + d_out;
            if (!std::isfinite(out)) {
                clear();
                return 0.0f;
            }
            return std::clamp(out, -para_.out_limit, para_.out_limit);
        }

        float operator()(const float &current, const float &target) {
            return update(current, target);
        }

    private:
        pid_para_t para_ = {};
        float last_current = 0, i_out = 0;
        bool has_prev_ = false;
    };
}
