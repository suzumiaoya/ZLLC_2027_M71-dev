/**
 * @file alg_traj_planner.cpp
 * @author suzumiaoya
 * @brief Generic online trajectory primitives implementation
 * @version V1.0
 * @date 2026-12-05
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_traj_planner.h"

/* Private inline helpers ----------------------------------------------------*/

namespace
{

inline float Clamp_Float(float val, float min_val, float max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}

inline float Positive_Or_Default(float val, float min_positive, float fallback)
{
    if (!std::isfinite(val) || val < min_positive)
    {
        return fallback;
    }
    return val;
}

} // namespace

/* Public functions ----------------------------------------------------------*/

float Alg_Sqrt_P_Velocity(float error, float kp, float a_brake, float v_max)
{
    if (!std::isfinite(error) || !std::isfinite(kp) || !std::isfinite(a_brake) || !std::isfinite(v_max) ||
        kp <= 0.0f || a_brake <= 0.0f || v_max <= 0.0f)
    {
        return 0.0f;
    }

    const float abs_e = fabsf(error);
    const float e_lin = a_brake / (kp * kp);
    float mag = 0.0f;
    if (abs_e <= e_lin)
    {
        mag = kp * abs_e;
    }
    else
    {
        mag = sqrtf(2.0f * a_brake * (abs_e - 0.5f * e_lin));
    }
    if (mag > v_max)
    {
        mag = v_max;
    }
    return (error >= 0.0f) ? mag : -mag;
}

/* Class_Vel_Smoother --------------------------------------------------------*/

void Class_Vel_Smoother::Init(float v_max,
                              float a_max,
                              float j_max,
                              float kv,
                              float q_min,
                              float q_max,
                              bool enable_pos_limit)
{
    Set_Limits(v_max, a_max, j_max);
    Kv = Positive_Or_Default(kv, 0.1f, 24.0f);
    Set_Position_Limits(q_min, q_max, enable_pos_limit);
    Reset(Pos_Limit_Enabled ? Clamp_Float(0.0f, Q_Min, Q_Max) : 0.0f, 0.0f, 0.0f);
}

void Class_Vel_Smoother::Set_V_Max(float v_max)
{
    if (std::isfinite(v_max) && v_max > 1e-4f)
    {
        V_Max = v_max;
    }
}

void Class_Vel_Smoother::Set_Limits(float v_max, float a_max, float j_max)
{
    V_Max = Positive_Or_Default(v_max, 1e-4f, 1.0f);
    A_Max = Positive_Or_Default(a_max, 1e-4f, 4.0f);
    J_Max = Positive_Or_Default(j_max, 1e-3f, 40.0f);
    J_Brake = 0.85f * J_Max;
}

void Class_Vel_Smoother::Set_Position_Limits(float q_min, float q_max, bool enable_pos_limit)
{
    if (!std::isfinite(q_min) || !std::isfinite(q_max))
    {
        Q_Min = 0.0f;
        Q_Max = 0.0f;
        Pos_Limit_Enabled = false;
        return;
    }
    if (q_min <= q_max)
    {
        Q_Min = q_min;
        Q_Max = q_max;
    }
    else
    {
        Q_Min = q_max;
        Q_Max = q_min;
    }
    Pos_Limit_Enabled = enable_pos_limit;
}

void Class_Vel_Smoother::Reset(float q_now, float qd_now, float qdd_now)
{
    Q_Ref = std::isfinite(q_now) ? q_now : 0.0f;
    if (Pos_Limit_Enabled)
    {
        Q_Ref = Clamp_Float(Q_Ref, Q_Min, Q_Max);
    }
    Qd_Ref = std::isfinite(qd_now) ? Clamp_Float(qd_now, -V_Max, V_Max) : 0.0f;
    Qdd_Ref = std::isfinite(qdd_now) ? Clamp_Float(qdd_now, -A_Max, A_Max) : 0.0f;
}

void Class_Vel_Smoother::Step(float v_des, float dt_s)
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        return;
    }
    if (!std::isfinite(v_des))
    {
        v_des = 0.0f;
    }
    v_des = Clamp_Float(v_des, -V_Max, V_Max);

    // 速度跟随内环：采用与外环对称的 C1 Sqrt-P + 半步前瞻，大调速按 J_Brake 抛物线无超调收口，小误差按 Kv 平滑贴合
    const float v_err = (v_des - Qd_Ref) - 0.5f * Qdd_Ref * dt_s;
    const float a_des = Alg_Sqrt_P_Velocity(v_err, Kv, J_Brake, A_Max);
    const float max_da = J_Max * dt_s;
    const float qdd_next = Clamp_Float(Qdd_Ref + Clamp_Float(a_des - Qdd_Ref, -max_da, max_da), -A_Max, A_Max);

    // 梯形积分并维持 (Q_Ref, Qd_Ref, Qdd_Ref) 离散运动学严格自洽
    float qd_next = Qd_Ref + 0.5f * (Qdd_Ref + qdd_next) * dt_s;
    float qdd_eff = qdd_next;
    if (qd_next > V_Max)
    {
        qd_next = V_Max;
        qdd_eff = Clamp_Float((qd_next - Qd_Ref) / dt_s, -A_Max, A_Max);
    }
    else if (qd_next < -V_Max)
    {
        qd_next = -V_Max;
        qdd_eff = Clamp_Float((qd_next - Qd_Ref) / dt_s, -A_Max, A_Max);
    }
    float q_next = Q_Ref + 0.5f * (Qd_Ref + qd_next) * dt_s;

    if (Pos_Limit_Enabled)
    {
        if (q_next >= Q_Max)
        {
            q_next = Q_Max;
            if (qd_next > 0.0f)
            {
                qd_next = 0.0f;
                qdd_eff = 0.0f;
            }
        }
        else if (q_next <= Q_Min)
        {
            q_next = Q_Min;
            if (qd_next < 0.0f)
            {
                qd_next = 0.0f;
                qdd_eff = 0.0f;
            }
        }
    }

    if (v_des == 0.0f && fabsf(qd_next) < 1e-4f && fabsf(qdd_eff) < 1e-3f)
    {
        qd_next = 0.0f;
        qdd_eff = 0.0f;
    }

    Q_Ref = q_next;
    Qd_Ref = qd_next;
    Qdd_Ref = qdd_eff;
}

/* Class_Pos_Vel_Planner -----------------------------------------------------*/

void Class_Pos_Vel_Planner::Init(float v_max,
                                 float a_max,
                                 float j_max,
                                 float kp_inner,
                                 float q_min,
                                 float q_max,
                                 bool enable_pos_limit)
{
    const float safe_a = Positive_Or_Default(a_max, 1e-4f, 4.0f);
    const float safe_j = Positive_Or_Default(j_max, 1e-3f, 40.0f);
    Kp_Inner = Positive_Or_Default(kp_inner, 0.1f, 8.0f);
    // 保留 30% 减速裕量，内环 Kv 自动按 3 倍外环带宽配对，并预估制动相位滞后 T_Brake_Lag
    A_Brake = 0.70f * safe_a;
    const float kv = 3.0f * Kp_Inner;
    Smoother.Init(v_max, safe_a, safe_j, kv, q_min, q_max, enable_pos_limit);
    T_Brake_Lag = (1.0f / kv) + 0.5f * A_Brake / Smoother.Get_J_Brake();
}

void Class_Pos_Vel_Planner::Set_V_Max(float v_max)
{
    Smoother.Set_V_Max(v_max);
}

void Class_Pos_Vel_Planner::Reset(float q_now, float qd_now, float qdd_now)
{
    Smoother.Reset(q_now, qd_now, qdd_now);
}

void Class_Pos_Vel_Planner::Step_Position(float q_cmd, float dt_s)
{
    const float q_ref = Smoother.Get_Position();
    const float qd_ref = Smoother.Get_Velocity();
    const float qdd_ref = Smoother.Get_Acceleration();
    if (!std::isfinite(q_cmd))
    {
        q_cmd = q_ref;
    }
    if (Smoother.Get_Pos_Limit_Enabled())
    {
        q_cmd = Clamp_Float(q_cmd, Smoother.Get_Q_Min(), Smoother.Get_Q_Max());
    }

    // 预测当前加速度按 J_Max 撤回 0 后的滑行态，叠加速度自适应内环滞后补偿
    const float t0 = fabsf(qdd_ref) / Smoother.Get_J_Max();
    const float q_coast = q_ref + qd_ref * t0 + (1.0f / 3.0f) * qdd_ref * t0 * t0;
    const float v_coast = qd_ref + 0.5f * qdd_ref * t0;

    const float j_brake = Smoother.Get_J_Brake();
    const float v_ramp = (A_Brake * A_Brake) / j_brake;
    const float alpha = Clamp_Float(fabsf(v_coast) / ((v_ramp > 1e-3f) ? v_ramp : 1e-3f), 0.0f, 1.0f);
    const float lag = (1.0f / Smoother.Get_Kv()) + alpha * (0.5f * A_Brake / j_brake);

    const float err_eff = (q_cmd - q_coast) - v_coast * lag;
    const float v_des = Alg_Sqrt_P_Velocity(err_eff, Kp_Inner, A_Brake, Smoother.Get_V_Max());
    Smoother.Step(v_des, dt_s);
}

void Class_Pos_Vel_Planner::Step_Velocity(float v_cmd, float dt_s)
{
    if (!std::isfinite(v_cmd))
    {
        v_cmd = 0.0f;
    }
    const float v_max = Smoother.Get_V_Max();
    v_cmd = Clamp_Float(v_cmd, -v_max, v_max);

    if (Smoother.Get_Pos_Limit_Enabled())
    {
        const float q_ref = Smoother.Get_Position();
        const float qd_ref = Smoother.Get_Velocity();
        const float qdd_ref = Smoother.Get_Acceleration();
        const float j_max = Smoother.Get_J_Max();

        // 若正朝某侧限位加速，计入将加速度按 J_Max 撤回 0 的滑行距离，避免高速接近限位时刹不住
        float q_pos = q_ref;
        float v_pos = qd_ref;
        if (qd_ref > 0.0f && qdd_ref > 0.0f)
        {
            const float t1 = qdd_ref / j_max;
            q_pos = q_ref + qd_ref * t1 + (1.0f / 3.0f) * qdd_ref * t1 * t1;
            v_pos = qd_ref + 0.5f * qdd_ref * t1;
        }

        float q_neg = q_ref;
        float v_neg = qd_ref;
        if (qd_ref < 0.0f && qdd_ref < 0.0f)
        {
            const float t1 = -qdd_ref / j_max;
            q_neg = q_ref + qd_ref * t1 + (1.0f / 3.0f) * qdd_ref * t1 * t1;
            v_neg = qd_ref + 0.5f * qdd_ref * t1;
        }

        const float raw_pos = Smoother.Get_Q_Max() - q_pos - ((v_pos > 0.0f) ? (v_pos * T_Brake_Lag) : 0.0f);
        const float raw_neg = q_neg - Smoother.Get_Q_Min() - ((v_neg < 0.0f) ? (-v_neg * T_Brake_Lag) : 0.0f);
        const float dist_pos = (raw_pos > 0.0f) ? raw_pos : 0.0f;
        const float dist_neg = (raw_neg > 0.0f) ? raw_neg : 0.0f;
        const float v_upper = Alg_Sqrt_P_Velocity(dist_pos, Kp_Inner, A_Brake, v_max);
        const float v_lower = -Alg_Sqrt_P_Velocity(dist_neg, Kp_Inner, A_Brake, v_max);
        v_cmd = Clamp_Float(v_cmd, v_lower, v_upper);
    }

    Smoother.Step(v_cmd, dt_s);
}
