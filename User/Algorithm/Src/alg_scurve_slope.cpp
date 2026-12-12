/**
 * @file alg_scurve_slope.cpp
 * @author suzumiaoya
 * @brief C1 连续平方根-比例引导律与通用二阶 S 曲线斜坡实现
 * @version V1.0
 * @date 2026-12-12
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_scurve_slope.h"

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

/* Public functions ----------------------------------------------------------*/

float Alg_C1_Sqrt_P(float error, float kp, float dd_brake, float d_max)
{
    if (kp <= 0.0f || dd_brake <= 0.0f || d_max <= 0.0f)
    {
        return 0.0f;
    }

    float abs_e = fabsf(error);
    float e_lin = dd_brake / (kp * kp);
    float mag = 0.0f;
    if (abs_e <= e_lin)
    {
        mag = kp * abs_e;
    }
    else
    {
        mag = sqrtf(2.0f * dd_brake * (abs_e - 0.5f * e_lin));
    }
    if (mag > d_max)
    {
        mag = d_max;
    }
    return (error >= 0.0f) ? mag : -mag;
}

/* Class_SCurve_Slope --------------------------------------------------------*/

void Class_SCurve_Slope::Init(float rate_max, float rate_slope_max, float kp, float val_max)
{
    Set_Limits(rate_max, rate_slope_max);
    Kp = kp;
    Val_Max = val_max;
    Reset(0.0f, 0.0f);
}

void Class_SCurve_Slope::Set_Val_Max(float val_max)
{
    Val_Max = val_max;
}

void Class_SCurve_Slope::Set_Limits(float rate_max, float rate_slope_max)
{
    Rate_Max = rate_max;
    Rate_Slope_Max = rate_slope_max;
    Rate_Brake = 0.85f * Rate_Slope_Max;
}

void Class_SCurve_Slope::Reset(float val_now, float rate_now)
{
    Value = (Val_Max > 0.0f) ? Constrain_Float(val_now, -Val_Max, Val_Max) : val_now;
    Rate = Constrain_Float(rate_now, -Rate_Max, Rate_Max);
}

void Class_SCurve_Slope::Step(float target, float dt_s)
{
    if (dt_s <= 0.0f)
    {
        return;
    }
    if (Val_Max > 0.0f)
    {
        target = Constrain_Float(target, -Val_Max, Val_Max);
    }

    // 半步前瞻引导律：大阶跃按 Rate_Brake 抛物线零超调收口，小误差按 Kp 线性贴合
    float err = (target - Value) - 0.5f * Rate * dt_s;
    float rate_des = Alg_C1_Sqrt_P(err, Kp, Rate_Brake, Rate_Max);
    float max_dr = Rate_Slope_Max * dt_s;
    float rate_next = Constrain_Float(Rate + Constrain_Float(rate_des - Rate, -max_dr, max_dr),
                                      -Rate_Max, Rate_Max);

    float val_next = Value + 0.5f * (Rate + rate_next) * dt_s;
    float rate_eff = rate_next;
    if (Val_Max > 0.0f)
    {
        if (val_next > Val_Max)
        {
            val_next = Val_Max;
            rate_eff = Constrain_Float((val_next - Value) / dt_s, -Rate_Max, Rate_Max);
        }
        else if (val_next < -Val_Max)
        {
            val_next = -Val_Max;
            rate_eff = Constrain_Float((val_next - Value) / dt_s, -Rate_Max, Rate_Max);
        }
    }

    // 归零收口死区，防止微幅数值残余
    if (target == 0.0f && fabsf(val_next) < 1e-4f && fabsf(rate_eff) < 1e-3f)
    {
        val_next = 0.0f;
        rate_eff = 0.0f;
    }

    Value = val_next;
    Rate = rate_eff;
}

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
