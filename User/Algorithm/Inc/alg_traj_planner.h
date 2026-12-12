/**
 * @file alg_traj_planner.h
 * @author suzumiaoya
 * @brief Generic online trajectory primitives: C1 Sqrt-P controller, jerk/accel-limited velocity smoother,
 *        and unified position/velocity planner (pure C++11, zero HAL/CMSIS/mechanism deps)
 * @version V1.0
 * @date 2026-12-05
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_TRAJ_PLANNER_H
#define ALG_TRAJ_PLANNER_H

/* Includes ------------------------------------------------------------------*/

#include <cmath>
#include <cstdint>

/* Exported function declarations --------------------------------------------*/

/**
 * @brief C1 连续平方根-比例速度引导律（外环：位置误差 -> 期望速度）
 * @note
 *   - 小误差区 (|e| <= a_brake / kp^2) 采用线性比例 v = kp * e，斜率有限且对阶梯流平滑；
 *   - 大误差区采用匀减速抛物线 sqrt(2 * a_brake * (|e| - 0.5 * e_lin))，确保大阶跃零超调；
 *   - 在切换点 e_lin 处函数值与一阶导数均连续（C1 连续）。
 *
 * @param error   位置误差 (目标 - 当前)，rad 或任意统一长度/角度单位
 * @param kp      小误差线性区比例增益，1/s
 * @param a_brake 制动减速抛物线标称减速度 (> 0)
 * @param v_max   最大输出速度幅值 (> 0)
 * @return float  期望速度 v_des（与 error 同号）
 */
float Alg_Sqrt_P_Velocity(float error, float kp, float a_brake, float v_max);

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Generic, 速度/加速度/加加速度三级限幅平滑器（内环：期望速度 -> 运动学自洽的 q/qd/qdd）
 * @note  可独立用于纯速度规划（如遥控器摇杆、底盘/云台平滑），也可配合 Alg_Sqrt_P_Velocity 组成位置规划。
 *
 */
class Class_Vel_Smoother
{
public:
    ~Class_Vel_Smoother() = default;

    /**
     * @brief 初始化速度平滑器参数（默认将当前参考态清零）
     *
     * @param v_max             速度上限 (> 0)
     * @param a_max             加速度上限 (> 0)
     * @param j_max             加加速度 (Jerk) 上限 (> 0)
     * @param kv                速度内环小误差比例增益 (> 0)，1/s（与外环 kp 语义对称）
     * @param q_min             位置下限
     * @param q_max             位置上限
     * @param enable_pos_limit  是否启用位置软限位钳位（默认 true）
     */
    void Init(float v_max,
              float a_max,
              float j_max,
              float kv,
              float q_min,
              float q_max,
              bool enable_pos_limit = true);

    void Set_V_Max(float v_max);
    void Set_Limits(float v_max, float a_max, float j_max);
    void Set_Position_Limits(float q_min, float q_max, bool enable_pos_limit = true);

    /**
     * @brief 无扰复位参考状态（通常在模式切入或目标跳变时调用）
     *
     */
    void Reset(float q_now, float qd_now = 0.0f, float qdd_now = 0.0f);

    /**
     * @brief 单步迭代（固定或变步长 dt_s > 0），更新运动学自洽的 Q_Ref / Qd_Ref / Qdd_Ref
     *
     */
    void Step(float v_des, float dt_s);

    float Get_Position() const { return Q_Ref; }
    float Get_Velocity() const { return Qd_Ref; }
    float Get_Acceleration() const { return Qdd_Ref; }
    float Get_V_Max() const { return V_Max; }
    float Get_A_Max() const { return A_Max; }
    float Get_J_Max() const { return J_Max; }
    float Get_Kv() const { return Kv; }
    float Get_J_Brake() const { return J_Brake; }
    float Get_Q_Min() const { return Q_Min; }
    float Get_Q_Max() const { return Q_Max; }
    bool Get_Pos_Limit_Enabled() const { return Pos_Limit_Enabled; }

private:
    float V_Max = 1.0f;
    float A_Max = 4.0f;
    float J_Max = 40.0f;
    float J_Brake = 34.0f;
    float Kv = 24.0f;
    float Q_Min = -1.0f;
    float Q_Max = 1.0f;
    bool Pos_Limit_Enabled = true;

    float Q_Ref = 0.0f;
    float Qd_Ref = 0.0f;
    float Qdd_Ref = 0.0f;
};

/**
 * @brief Generic, 组合式统一位置/速度规划器（外环 C1 Sqrt-P + 内环对称 C1 Sqrt-P Class_Vel_Smoother）
 * @note
 *   - Init 时自动按 A_Brake = 0.70 * a_max、kv = 3.0 * kp_inner（内环 J_Brake = 0.85 * j_max）配对，
 *     并在外环与软限位刹车中计入 Qdd_Ref 的 Jerk 撤出滑行前瞻，兼顾平滑跟踪与零超调零回弹；
 *   - 速度模式 Step_Velocity 内置软限位 Sqrt-P 刹车包络，防撞硬限位。
 *
 */
class Class_Pos_Vel_Planner
{
public:
    ~Class_Pos_Vel_Planner() = default;

    void Init(float v_max,
              float a_max,
              float j_max,
              float kp_inner,
              float q_min,
              float q_max,
              bool enable_pos_limit = true);

    void Set_V_Max(float v_max);
    void Reset(float q_now, float qd_now = 0.0f, float qdd_now = 0.0f);

    void Step_Position(float q_cmd, float dt_s);
    void Step_Velocity(float v_cmd, float dt_s);

    float Get_Position() const { return Smoother.Get_Position(); }
    float Get_Velocity() const { return Smoother.Get_Velocity(); }
    float Get_Acceleration() const { return Smoother.Get_Acceleration(); }
    const Class_Vel_Smoother &Get_Smoother() const { return Smoother; }

private:
    Class_Vel_Smoother Smoother;
    float Kp_Inner = 8.0f;
    float A_Brake = 2.8f;
    float T_Brake_Lag = 0.08f;
};

#endif // ALG_TRAJ_PLANNER_H
