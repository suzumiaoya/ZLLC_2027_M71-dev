/**
 * @file alg_traj_planner.h
 * @author suzumiaoya
 * @brief 三阶 C2 连续位置轨迹规划器（外环 Alg_C1_Sqrt_P + 内环 Class_SCurve_Slope）
 * @version V1.1
 * @date 2026-12-12
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_TRAJ_PLANNER_H
#define ALG_TRAJ_PLANNER_H

/* Includes ------------------------------------------------------------------*/

#include "alg_scurve_slope.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Generic, 三阶位置轨迹规划器（同时限幅速度、加速度、加加速度，带位置软限位）
 * @note
 *   - 外环通过 Alg_C1_Sqrt_P（含加速度撤出滑行前瞻与滞后补偿）生成期望速度 v_des；
 *   - 内环持有 Class_SCurve_Slope 平滑速度并产出运动学自洽的 (qd, qdd)，再梯形积分更新参考位置 q；
 *   - 自动按 A_Brake = 0.70 * a_max、kv = 3.0 * kp_pos（内环制动 Jerk = 0.85 * j_max）配对。
 *
 */
class Class_Pos_Planner
{
public:
    ~Class_Pos_Planner() = default;

    /**
     * @brief 初始化位置规划器参数（默认参考态置零或钳位至软限位内）
     *
     * @param v_max             最大速度 (> 0)
     * @param a_max             最大加速度 (> 0)
     * @param j_max             最大加加速度 Jerk (> 0)
     * @param kp_pos            位置外环小误差增益 (> 0)，单位 1/s
     * @param q_min             位置软限位下限
     * @param q_max             位置软限位上限
     * @param enable_pos_limit  是否启用位置软限位（默认 true）
     */
    void Init(float v_max,
              float a_max,
              float j_max,
              float kp_pos,
              float q_min,
              float q_max,
              bool enable_pos_limit = true);

    void Set_V_Max(float v_max);
    void Set_Position_Limits(float q_min, float q_max, bool enable_pos_limit = true);

    /**
     * @brief 无扰复位参考位置、速度与加速度
     *
     */
    void Reset(float q_now, float qd_now = 0.0f, float qdd_now = 0.0f);

    /**
     * @brief 单步位置跟踪迭代（步长 dt_s > 0）
     *
     */
    void Step(float q_cmd, float dt_s);

    float Get_Position() const { return Q_Ref; }
    float Get_Velocity() const { return Vel_Slope.Get_Value(); }
    float Get_Acceleration() const { return Vel_Slope.Get_Rate(); }
    float Get_V_Max() const { return Vel_Slope.Get_Val_Max(); }
    float Get_Q_Min() const { return Q_Min; }
    float Get_Q_Max() const { return Q_Max; }
    bool Get_Pos_Limit_Enabled() const { return Pos_Limit_Enabled; }
    const Class_SCurve_Slope &Get_Vel_Slope() const { return Vel_Slope; }

private:
    Class_SCurve_Slope Vel_Slope;
    float Kp_Pos = 8.0f;
    float A_Brake = 2.8f;

    float Q_Min = -1.0f;
    float Q_Max = 1.0f;
    bool Pos_Limit_Enabled = true;
    float Q_Ref = 0.0f;
};

#endif // ALG_TRAJ_PLANNER_H

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
