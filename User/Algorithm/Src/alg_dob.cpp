/**
 * @file alg_dob.cpp
 * @author suzumiaoya
 * @brief Generic 2nd-order cascaded momentum disturbance observer implementation
 * @version V1.0
 * @date 2026-12-31
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_dob.h"

#include <cmath>

/* Private helpers -----------------------------------------------------------*/

namespace
{

constexpr float DOB_MAX_GAIN = 0.95f;

inline float Clamp_Float(float val, float lo, float hi)
{
    if (val < lo)
    {
        return lo;
    }
    if (val > hi)
    {
        return hi;
    }
    return val;
}

} // namespace

/* Function prototypes -------------------------------------------------------*/

void Class_Momentum_DOB::Init(float omega_o,
                              float omega_f,
                              float nominal_inertia,
                              float max_torque,
                              float gain,
                              bool enable)
{
    Param.Omega_O = (omega_o > 0.0f) ? omega_o : 0.0f;
    Param.Omega_F = (omega_f > 0.0f) ? omega_f : 0.0f;
    Param.Nominal_Inertia = (nominal_inertia > 0.0f) ? nominal_inertia : 0.0f;
    Param.Max_Torque = (max_torque > 0.0f) ? max_torque : 0.0f;
    Param.Gain = Clamp_Float(gain, 0.0f, DOB_MAX_GAIN);
    Param.Enable = enable;
    Reset(0.0f, 0.0f);
}

void Class_Momentum_DOB::Reset(float qd_now, float qd_ref)
{
    const float omega_o = (Param.Omega_O > 0.0f) ? Param.Omega_O : 0.0f;
    const float j_n = (Param.Nominal_Inertia > 0.0f) ? Param.Nominal_Inertia : 0.0f;
    const float qd_err = (std::isfinite(qd_now) && std::isfinite(qd_ref)) ? (qd_now - qd_ref) : 0.0f;

    State.Z1 = omega_o * j_n * qd_err;
    State.D_Hat_Raw = 0.0f;
    State.D_Hat = 0.0f;
    State.Out_Torque = 0.0f;
}

float Class_Momentum_DOB::Update(float tau_pd, float qd_now, float qd_ref, float dt_s)
{
    if (!Param.Enable ||
        (Param.Omega_O <= 0.0f) ||
        (Param.Max_Torque <= 0.0f) ||
        (dt_s <= 0.0f) ||
        !std::isfinite(tau_pd) ||
        !std::isfinite(qd_now) ||
        !std::isfinite(qd_ref) ||
        !std::isfinite(dt_s))
    {
        Reset(qd_now, qd_ref);
        return 0.0f;
    }

    const float omega_o = Param.Omega_O;
    const float j_n = (Param.Nominal_Inertia > 0.0f) ? Param.Nominal_Inertia : 0.0f;
    const float gain = Clamp_Float(Param.Gain, 0.0f, DOB_MAX_GAIN);
    const float max_torque = Param.Max_Torque;

    // 1. 一级无微分动量扰动估计：d_hat_1 = z_1 - omega_o * J_n * (qd_now - qd_ref)
    const float p_err = j_n * (qd_now - qd_ref);
    const float d_raw = State.Z1 - omega_o * p_err;

    // 2. 用上一拍限幅后的实际补偿力矩反馈回积分状态，自带抗积分饱和（Anti-Windup）
    const float u_net = tau_pd + State.Out_Torque;
    const float alpha_o = 1.0f - std::exp(-omega_o * dt_s);
    State.Z1 += alpha_o * (u_net - d_raw);
    State.D_Hat_Raw = d_raw;

    // 3. 二级串联低通滚降（Omega_F <= 0 时退化为一阶便于 A/B 对比）
    if (Param.Omega_F > 0.0f)
    {
        const float alpha_f = 1.0f - std::exp(-Param.Omega_F * dt_s);
        State.D_Hat += alpha_f * (d_raw - State.D_Hat);
    }
    else
    {
        State.D_Hat = d_raw;
    }

    // 4. 有漏缩放并硬限幅输出
    State.Out_Torque = Clamp_Float(gain * State.D_Hat, -max_torque, max_torque);
    return State.Out_Torque;
}

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
