/**
 * @file alg_dob.h
 * @author suzumiaoya
 * @brief Generic 2nd-order cascaded momentum disturbance observer (mechanism-agnostic, no HAL/CMSIS deps)
 * @version V1.0
 * @date 2026-12-31
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_DOB_H
#define ALG_DOB_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 二阶串联动量扰动观测器可调参数（关节输出轴侧单位，公开便于 Watch 在线调参）
 *
 */
struct Struct_Momentum_DOB_Param
{
    float Omega_O = 0.0f;         // 一级动量观测器带宽 (rad/s)，<= 0 时自动禁用
    float Omega_F = 0.0f;         // 二级串联低通带宽 (rad/s)；<= 0 时退化为一阶便于 A/B 对比
    float Nominal_Inertia = 0.0f; // 名义等效惯量 J_n (kg·m²)，建议按满载上限保守偏大取值
    float Gain = 0.85f;           // 有漏补偿增益 gamma ∈ [0, 0.95]
    float Max_Torque = 0.0f;      // 输出力矩硬限幅 (Nm)，<= 0 时输出恒为 0
    bool Enable = false;          // 总开关（默认关闭；置 false 时 Update 自动无扰复位并输出 0）
};

/**
 * @brief 二阶串联动量扰动观测器内部运行状态与观测输出（公开便于 Watch/遥测查看）
 *
 */
struct Struct_Momentum_DOB_State
{
    float Z1 = 0.0f;         // 一级动量观测器积分状态 (Nm)
    float D_Hat_Raw = 0.0f;  // 一级无微分扰动估计值 (Nm)
    float D_Hat = 0.0f;      // 二级低通滤波后的扰动估计值 (Nm)
    float Out_Torque = 0.0f; // 乘增益并限幅后的最终前馈补偿力矩 (Nm)
};

/**
 * @brief Generic, 二阶串联动量扰动观测器（无微分、自带限幅抗饱和与无扰复位）
 * @note
 *   - 数学模型：d = (tau_pd + tau_dob) - J_n * d(qd_now - qd_ref)/dt；
 *   - 一级观测器：d_hat_1 = z_1 - omega_o * J_n * (qd_now - qd_ref)，
 *                 dz_1/dt = omega_o * (tau_pd + out_clamped - d_hat_1)；
 *   - 二级滚降滤波：d_hat_2 = LPF(omega_f, d_hat_1)，以 -20 dB/dec 抑制编码器量化噪与结构高频共振；
 *   - 离散化采用精确指数滤波系数 alpha = 1 - exp(-omega * dt)，支持在线修改带宽即时生效。
 *
 */
class Class_Momentum_DOB
{
public:
    Struct_Momentum_DOB_Param Param;
    Struct_Momentum_DOB_State State;

    void Init(float omega_o,
              float omega_f,
              float nominal_inertia,
              float max_torque,
              float gain = 0.85f,
              bool enable = false);

    /**
     * @brief 无扰复位内部状态，使切回使能首拍的观测输出严格为 0
     *
     * @param qd_now 当前实际角速度 (rad/s)
     * @param qd_ref 当前参考角速度 (rad/s)
     */
    void Reset(float qd_now = 0.0f, float qd_ref = 0.0f);

    /**
     * @brief 单步更新扰动估计并返回限幅后的补偿力矩 (Nm)
     *
     * @param tau_pd 等效关节侧 PD 力矩 Kp*(q_ref - q_now) + Kd*(qd_ref - qd_now) (Nm)
     * @param qd_now 当前实际关节角速度 (rad/s)
     * @param qd_ref 当前参考关节角速度 (rad/s)
     * @param dt_s   控制周期 (s)，须 > 0
     * @return float 限幅后的扰动补偿前馈力矩 (Nm)
     */
    float Update(float tau_pd, float qd_now, float qd_ref, float dt_s);
};

#endif // ALG_DOB_H

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
