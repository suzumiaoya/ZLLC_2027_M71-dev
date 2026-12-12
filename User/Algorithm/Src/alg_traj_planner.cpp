/**
 * @file alg_traj_planner.cpp
 * @author suzumiaoya
 * @brief 三阶 C2 连续位置轨迹规划器实现
 * @version V1.1
 * @date 2026-12-12
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_traj_planner.h"

/* Private functions ---------------------------------------------------------*/

static inline float Constrain_Float(float val, float min_val, float max_val)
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

/* Class_Pos_Planner ---------------------------------------------------------*/

void Class_Pos_Planner::Init(float v_max,
                             float a_max,
                             float j_max,
                             float kp_pos,
                             float q_min,
                             float q_max,
                             bool enable_pos_limit)
{
    Kp_Pos = kp_pos;
    // 保留 30% 减速裕量，速度内环增益自动按 3 倍外环带宽配对
    A_Brake = 0.70f * a_max;
    Vel_Slope.Init(a_max, j_max, 3.0f * Kp_Pos, v_max);
    Set_Position_Limits(q_min, q_max, enable_pos_limit);
    Reset(Pos_Limit_Enabled ? Constrain_Float(0.0f, Q_Min, Q_Max) : 0.0f, 0.0f, 0.0f);
}

void Class_Pos_Planner::Set_V_Max(float v_max)
{
    Vel_Slope.Set_Val_Max(v_max);
}

void Class_Pos_Planner::Set_Position_Limits(float q_min, float q_max, bool enable_pos_limit)
{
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

void Class_Pos_Planner::Reset(float q_now, float qd_now, float qdd_now)
{
    Q_Ref = Pos_Limit_Enabled ? Constrain_Float(q_now, Q_Min, Q_Max) : q_now;
    Vel_Slope.Reset(qd_now, qdd_now);
}

void Class_Pos_Planner::Step(float q_cmd, float dt_s)
{
    if (dt_s <= 0.0f)
    {
        return;
    }
    if (Pos_Limit_Enabled)
    {
        q_cmd = Constrain_Float(q_cmd, Q_Min, Q_Max);
    }

    float q_ref = Q_Ref;
    float qd_ref = Vel_Slope.Get_Value();
    float qdd_ref = Vel_Slope.Get_Rate();
    float j_max = Vel_Slope.Get_Rate_Slope_Max();
    float j_brake = Vel_Slope.Get_Rate_Brake();

    // 预测当前加速度按 j_max 撤回 0 后的滑行态，叠加速度自适应内环滞后补偿
    float t0 = fabsf(qdd_ref) / j_max;
    float q_coast = q_ref + qd_ref * t0 + (1.0f / 3.0f) * qdd_ref * t0 * t0;
    float v_coast = qd_ref + 0.5f * qdd_ref * t0;

    float v_ramp = (A_Brake * A_Brake) / j_brake;
    float alpha = Constrain_Float(fabsf(v_coast) / ((v_ramp > 1e-3f) ? v_ramp : 1e-3f), 0.0f, 1.0f);
    float lag = (1.0f / Vel_Slope.Get_Kp()) + alpha * (0.5f * A_Brake / j_brake);

    float err_eff = (q_cmd - q_coast) - v_coast * lag;
    float v_des = Alg_C1_Sqrt_P(err_eff, Kp_Pos, A_Brake, Vel_Slope.Get_Val_Max());

    Vel_Slope.Step(v_des, dt_s);
    float qd_next = Vel_Slope.Get_Value();
    float q_next = q_ref + 0.5f * (qd_ref + qd_next) * dt_s;

    if (Pos_Limit_Enabled)
    {
        if (q_next >= Q_Max)
        {
            q_next = Q_Max;
            if (qd_next > 0.0f)
            {
                Vel_Slope.Reset(0.0f, 0.0f);
            }
        }
        else if (q_next <= Q_Min)
        {
            q_next = Q_Min;
            if (qd_next < 0.0f)
            {
                Vel_Slope.Reset(0.0f, 0.0f);
            }
        }
    }

    Q_Ref = q_next;
}

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
