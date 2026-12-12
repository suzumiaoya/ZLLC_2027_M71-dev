/**
 * @file alg_scurve_slope.h
 * @author suzumiaoya
 * @brief C1 连续平方根-比例引导律与通用二阶 S 曲线斜坡（无硬件与机构依赖）
 * @version V1.0
 * @date 2026-12-12
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_SCURVE_SLOPE_H
#define ALG_SCURVE_SLOPE_H

/* Includes ------------------------------------------------------------------*/

#include <cmath>
#include <cstdint>

/* Exported function declarations --------------------------------------------*/

/**
 * @brief C1 连续平方根-比例引导律（无状态、量纲无关）
 * @note
 *   - 小误差区 (|error| <= dd_brake / kp^2) 采用线性比例 kp * error；
 *   - 大误差区采用匀减速抛物线 sqrt(2 * dd_brake * (|error| - 0.5 * e_lin))，保证大阶跃零超调；
 *   - 切换点处函数值与一阶导数均连续（C1 连续），可用于位置->速度或速度->加速度等一阶导引导。
 *
 * @param error     物理量误差 (目标 - 当前)
 * @param kp        小误差线性区比例增益 (> 0)，单位 1/s
 * @param dd_brake  制动段二阶导上限 (> 0)
 * @param d_max     输出一阶导幅值上限 (> 0)
 * @return float    期望一阶导数（与 error 同号）
 */
float Alg_C1_Sqrt_P(float error, float kp, float dd_brake, float d_max);

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Generic, 通用二阶 S 曲线斜坡（C1 连续版 Class_Slope）
 * @note
 *   - 内部组合 Alg_C1_Sqrt_P 引导律与斜率限幅，同时约束物理量的一阶导 Rate 与二阶导 Rate_Slope；
 *   - 不含位置积分与软限位，可直接用于摩擦轮转速、底盘轮速/刚体速度平滑，也可作为高阶规划器内环。
 *
 */
class Class_SCurve_Slope
{
public:
    ~Class_SCurve_Slope() = default;

    /**
     * @brief 初始化 S 曲线斜坡参数（默认状态清零）
     *
     * @param rate_max        一阶导幅值上限 (> 0)
     * @param rate_slope_max  二阶导幅值上限 (> 0)
     * @param kp              小误差比例增益 (> 0)，单位 1/s
     * @param val_max         输出对称幅值上限（<= 0 表示不限制输出幅值）
     */
    void Init(float rate_max, float rate_slope_max, float kp, float val_max = 0.0f);

    void Set_Val_Max(float val_max);
    void Set_Limits(float rate_max, float rate_slope_max);

    /**
     * @brief 无扰复位当前状态与导数
     *
     */
    void Reset(float val_now, float rate_now = 0.0f);

    /**
     * @brief 单步迭代（步长 dt_s > 0），更新平滑后的 Value 与一阶导 Rate
     *
     */
    void Step(float target, float dt_s);

    float Get_Value() const { return Value; }
    float Get_Rate() const { return Rate; }
    float Get_Val_Max() const { return Val_Max; }
    float Get_Rate_Max() const { return Rate_Max; }
    float Get_Rate_Slope_Max() const { return Rate_Slope_Max; }
    float Get_Rate_Brake() const { return Rate_Brake; }
    float Get_Kp() const { return Kp; }

private:
    float Val_Max = 0.0f;
    float Rate_Max = 4.0f;
    float Rate_Slope_Max = 40.0f;
    float Rate_Brake = 34.0f;
    float Kp = 24.0f;

    float Value = 0.0f;
    float Rate = 0.0f;
};

#endif // ALG_SCURVE_SLOPE_H

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
