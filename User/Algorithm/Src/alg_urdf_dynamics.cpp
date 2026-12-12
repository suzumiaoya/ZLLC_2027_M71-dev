/**
 * @file alg_urdf_dynamics.cpp
 * @author suzumiaoya
 * @brief Generic serial URDF inverse dynamics implementation (RNEA)
 * @version V1.0
 * @date 2026-12-01
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_urdf_dynamics.h"

using namespace urdf_math;

/* Private inline helpers ----------------------------------------------------*/

namespace
{

/**
 * @brief 对称 3x3 惯量矩阵乘三维向量：out = I_com * v
 * @note  I 为子连杆自身坐标系下绕质心的惯量张量对称压缩存储：[ixx, ixy, ixz, iyy, iyz, izz]
 *
 */
inline void SymMat3_Mul_Vec3(const float I[6], const float v[3], float out[3])
{
    const float o0 = I[0] * v[0] + I[1] * v[1] + I[2] * v[2];
    const float o1 = I[1] * v[0] + I[3] * v[1] + I[4] * v[2];
    const float o2 = I[2] * v[0] + I[4] * v[1] + I[5] * v[2];
    out[0] = o0;
    out[1] = o1;
    out[2] = o2;
}

/**
 * @brief 计算关节 i 的父连杆坐标系到子连杆坐标系的相对旋转矩阵 R_rel = R_parent_child
 * @note
 *   - URDF 定义：P_parent = p_i + R_fixed * R_axis(q_i) * P_child，故 R_rel = R_fixed * Rj；
 *   - 前向递推将父系运动量旋入子系时使用 R_rel^T（Mat3_Transpose_Mul_Vec3）；
 *   - 后向递推将子系作用力/力矩旋回父系时使用 R_rel（Mat3_Mul_Vec3）。
 *
 */
inline bool Compute_Joint_Rel_Rot(const Struct_URDF_Joint &joint,
                                  const float *q,
                                  float R_rel[9])
{
    if (joint.type == URDF_Joint_Type_FIXED)
    {
        for (uint8_t k = 0U; k < 9U; ++k)
        {
            R_rel[k] = joint.R_fixed[k];
        }
        return true;
    }

    if (q == nullptr)
    {
        return false;
    }

    const float qi = q[joint.q_index];
    if (!std::isfinite(qi))
    {
        return false;
    }

    float Rj[9];
    Mat3_Rodrigues(joint.axis, qi, Rj);
    Mat3_Mul(joint.R_fixed, Rj, R_rel);
    return true;
}

} // namespace

/* Function prototypes -------------------------------------------------------*/

void Class_URDF_Dynamics::Init(const Struct_URDF_Model *model)
{
    Model = nullptr;
    Gravity_Base[0] = 0.0f;
    Gravity_Base[1] = 0.0f;
    Gravity_Base[2] = DEFAULT_GRAVITY_Z;
    for (uint8_t i = 0U; i < URDF_MAX_DOF; ++i)
    {
        Last_Torque[i] = 0.0f;
    }

    if ((model == nullptr) ||
        (model->joints == nullptr) ||
        (model->joint_num == 0U) ||
        (model->joint_num > URDF_MAX_JOINTS) ||
        (model->dof > URDF_MAX_DOF))
    {
        return;
    }

    for (uint8_t i = 0U; i < model->joint_num; ++i)
    {
        const Struct_URDF_Joint &j = model->joints[i];
        if (j.type != URDF_Joint_Type_FIXED)
        {
            if ((j.q_index < 0) || (j.q_index >= static_cast<int8_t>(model->dof)))
            {
                return;
            }
        }
    }

    Model = model;
}

void Class_URDF_Dynamics::Set_Gravity(const float g_base[3])
{
    if (g_base == nullptr)
    {
        return;
    }
    if (!std::isfinite(g_base[0]) || !std::isfinite(g_base[1]) || !std::isfinite(g_base[2]))
    {
        return;
    }
    Gravity_Base[0] = g_base[0];
    Gravity_Base[1] = g_base[1];
    Gravity_Base[2] = g_base[2];
}

void Class_URDF_Dynamics::Get_Gravity(float g_base_out[3]) const
{
    if (g_base_out == nullptr)
    {
        return;
    }
    g_base_out[0] = Gravity_Base[0];
    g_base_out[1] = Gravity_Base[1];
    g_base_out[2] = Gravity_Base[2];
}

bool Class_URDF_Dynamics::RNEA(const float *q,
                               const float *qd,
                               const float *qdd,
                               float *tau_out,
                               uint8_t end_joint_idx)
{
    if ((Model == nullptr) || (tau_out == nullptr))
    {
        return false;
    }

    const uint8_t end_idx = (end_joint_idx == URDF_JOINT_END)
                                ? static_cast<uint8_t>(Model->joint_num - 1U)
                                : end_joint_idx;
    if (end_idx >= Model->joint_num)
    {
        return false;
    }

    // 先写入临时缓冲；任一步校验失败均直接返回 false，保证 tau_out 与 Last_Torque 不被部分改写
    float tau_tmp[URDF_MAX_DOF] = {};
    const bool ok = ((qd == nullptr) && (qdd == nullptr))
                        ? RNEA_Gravity_Only(q, end_idx, tau_tmp)
                        : RNEA_Full(q, qd, qdd, end_idx, tau_tmp);
    if (!ok)
    {
        return false;
    }

    for (uint8_t i = 0U; i < Model->dof; ++i)
    {
        tau_out[i] = tau_tmp[i];
        Last_Torque[i] = tau_tmp[i];
    }
    for (uint8_t i = Model->dof; i < URDF_MAX_DOF; ++i)
    {
        Last_Torque[i] = 0.0f;
    }

    return true;
}

bool Class_URDF_Dynamics::RNEA_Gravity_Only(const float *q,
                                            uint8_t end_idx,
                                            float tau_tmp[URDF_MAX_DOF]) const
{
    float R_rel[URDF_MAX_JOINTS][9];
    float a_lin[URDF_MAX_JOINTS][3];

    // 第一步（前向递推，base -> end_idx）：
    // 静态仅重力场景下 omega = alpha = 0，只需把基座虚拟加速度 a_0 = -g_base 沿旋转矩阵逐级投影到各子连杆系；
    // 物理含义：重力场 g 相当于整个机械臂以 a_0 = -g 向上加速所需的等效支撑力（如 g=-Z 时，需要 +Z 向上托住连杆）
    float a_parent[3] = {-Gravity_Base[0], -Gravity_Base[1], -Gravity_Base[2]};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = Model->joints[i];
        if (!Compute_Joint_Rel_Rot(joint, q, R_rel[i]))
        {
            return false;
        }
        // a_i = R_rel[i]^T * a_{i-1}，将父系下的等效重力加速度向量变换到第 i 号子连杆坐标系
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_parent, a_lin[i]);
        a_parent[0] = a_lin[i][0];
        a_parent[1] = a_lin[i][1];
        a_parent[2] = a_lin[i][2];
    }

    // 第二步（后向递推，end_idx -> 0）：
    // 从末端连杆向基座回传受力/力矩螺旋 (f, n)，其中 f_next / n_next 表示相邻下一子连杆施加在本关节原点上的反作用力与反作用力矩（子系表达）
    float f_next[3] = {0.0f, 0.0f, 0.0f};
    float n_next[3] = {0.0f, 0.0f, 0.0f};

    for (int16_t i = static_cast<int16_t>(end_idx); i >= 0; --i)
    {
        const Struct_URDF_Joint &joint = Model->joints[i];

        // 本连杆平衡自身重力所需的净力 F_i = m_i * (-g)_i，作用于质心 joint.com
        const float F_i[3] = {
            joint.mass * a_lin[i][0],
            joint.mass * a_lin[i][1],
            joint.mass * a_lin[i][2],
        };

        // 力臂叉乘 c_i x F_i：将质心处的支撑力 F_i 折算为绕本连杆原点（即第 i 号关节中心）所需的静力矩
        float f_cur[3] = {F_i[0], F_i[1], F_i[2]};
        float n_cur[3];
        Vec3_Cross(joint.com, F_i, n_cur);

        if (i < static_cast<int16_t>(end_idx))
        {
            // 把子连杆 (i+1) 的反作用力/力矩从子系旋回本系（右/左乘 R_child），再加上子关节原点平移 p_{i+1} 产生的力臂矩 p_{i+1} x f_from_child
            const Struct_URDF_Joint &child_joint = Model->joints[i + 1];
            const float *R_child = R_rel[i + 1];

            float f_from_child[3];
            float n_from_child[3];
            float p_cross_f[3];
            Mat3_Mul_Vec3(R_child, f_next, f_from_child);
            Mat3_Mul_Vec3(R_child, n_next, n_from_child);
            Vec3_Cross(child_joint.xyz, f_from_child, p_cross_f);

            f_cur[0] += f_from_child[0];
            f_cur[1] += f_from_child[1];
            f_cur[2] += f_from_child[2];

            n_cur[0] += n_from_child[0] + p_cross_f[0];
            n_cur[1] += n_from_child[1] + p_cross_f[1];
            n_cur[2] += n_from_child[2] + p_cross_f[2];
        }

        if (joint.type != URDF_Joint_Type_FIXED)
        {
            // 广义力矩投影：只有沿着关节自由度轴线 axis 分量的力矩需要由电机提供，其余正交方向力矩由机械轴承/结构承受
            tau_tmp[joint.q_index] = Vec3_Dot(n_cur, joint.axis);
        }

        f_next[0] = f_cur[0];
        f_next[1] = f_cur[1];
        f_next[2] = f_cur[2];
        n_next[0] = n_cur[0];
        n_next[1] = n_cur[1];
        n_next[2] = n_cur[2];
    }

    return true;
}

bool Class_URDF_Dynamics::RNEA_Full(const float *q,
                                    const float *qd,
                                    const float *qdd,
                                    uint8_t end_idx,
                                    float tau_tmp[URDF_MAX_DOF]) const
{
    float R_rel[URDF_MAX_JOINTS][9];
    float omega[URDF_MAX_JOINTS][3]; // 各子连杆在自身坐标系下的绝对角速度 w_i
    float alpha[URDF_MAX_JOINTS][3]; // 各子连杆在自身坐标系下的绝对角加速度 alpha_i
    float a_com[URDF_MAX_JOINTS][3]; // 各子连杆质心在自身坐标系下的合成线加速度（含虚拟重力 -g）

    // 第一步（前向递推，base -> end_idx）：基座静止，仅注入等效重力线加速度 a_0 = -g_base
    float w_p[3] = {0.0f, 0.0f, 0.0f};
    float alpha_p[3] = {0.0f, 0.0f, 0.0f};
    float a_p[3] = {-Gravity_Base[0], -Gravity_Base[1], -Gravity_Base[2]};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = Model->joints[i];
        if (!Compute_Joint_Rel_Rot(joint, q, R_rel[i]))
        {
            return false;
        }

        // 将父连杆的角速度、角加速度旋入第 i 号子连杆系
        float w_in[3];
        float alpha_in[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], w_p, w_in);
        Mat3_Transpose_Mul_Vec3(R_rel[i], alpha_p, alpha_in);

        // 刚体运动学传递公式（先在父系下求子关节原点的线加速度）：
        // a_origin_parent = a_p + (alpha_p x p_i) [切向加速度] + (w_p x (w_p x p_i)) [向心加速度]
        float alpha_cross_p[3];
        float w_cross_p[3];
        float w_cross_wp[3];
        Vec3_Cross(alpha_p, joint.xyz, alpha_cross_p);
        Vec3_Cross(w_p, joint.xyz, w_cross_p);
        Vec3_Cross(w_p, w_cross_p, w_cross_wp);

        const float a_origin_p[3] = {
            a_p[0] + alpha_cross_p[0] + w_cross_wp[0],
            a_p[1] + alpha_cross_p[1] + w_cross_wp[1],
            a_p[2] + alpha_cross_p[2] + w_cross_wp[2],
        };
        // 将子连杆原点处的线加速度旋入子系：a_lin = R_rel[i]^T * a_origin_parent
        float a_lin[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_origin_p, a_lin);

        if (joint.type != URDF_Joint_Type_FIXED)
        {
            const float qd_i = (qd != nullptr) ? qd[joint.q_index] : 0.0f;
            const float qdd_i = (qdd != nullptr) ? qdd[joint.q_index] : 0.0f;
            if (!std::isfinite(qd_i) || !std::isfinite(qdd_i))
            {
                return false;
            }

            // 转动关节附加相对运动：
            // w_i     = w_in + axis * qd_i
            // alpha_i = alpha_in + w_in x (axis * qd_i) [科氏角加速度耦合项] + axis * qdd_i
            const float u_qd[3] = {
                joint.axis[0] * qd_i,
                joint.axis[1] * qd_i,
                joint.axis[2] * qd_i,
            };
            float w_cross_u[3];
            Vec3_Cross(w_in, u_qd, w_cross_u);

            omega[i][0] = w_in[0] + u_qd[0];
            omega[i][1] = w_in[1] + u_qd[1];
            omega[i][2] = w_in[2] + u_qd[2];

            alpha[i][0] = alpha_in[0] + w_cross_u[0] + joint.axis[0] * qdd_i;
            alpha[i][1] = alpha_in[1] + w_cross_u[1] + joint.axis[1] * qdd_i;
            alpha[i][2] = alpha_in[2] + w_cross_u[2] + joint.axis[2] * qdd_i;
        }
        else
        {
            // FIXED 固定关节无相对转速/角加速度，直接继承父连杆角运动
            omega[i][0] = w_in[0];
            omega[i][1] = w_in[1];
            omega[i][2] = w_in[2];

            alpha[i][0] = alpha_in[0];
            alpha[i][1] = alpha_in[1];
            alpha[i][2] = alpha_in[2];
        }

        // 将子连杆原点线加速度进一步移轴到质心 com：
        // a_com_i = a_lin + (alpha_i x com) + (w_i x (w_i x com))
        float alpha_cross_c[3];
        float w_cross_c[3];
        float w_cross_wc[3];
        Vec3_Cross(alpha[i], joint.com, alpha_cross_c);
        Vec3_Cross(omega[i], joint.com, w_cross_c);
        Vec3_Cross(omega[i], w_cross_c, w_cross_wc);

        a_com[i][0] = a_lin[0] + alpha_cross_c[0] + w_cross_wc[0];
        a_com[i][1] = a_lin[1] + alpha_cross_c[1] + w_cross_wc[1];
        a_com[i][2] = a_lin[2] + alpha_cross_c[2] + w_cross_wc[2];

        w_p[0] = omega[i][0];
        w_p[1] = omega[i][1];
        w_p[2] = omega[i][2];
        alpha_p[0] = alpha[i][0];
        alpha_p[1] = alpha[i][1];
        alpha_p[2] = alpha[i][2];
        a_p[0] = a_lin[0];
        a_p[1] = a_lin[1];
        a_p[2] = a_lin[2];
    }

    // 第二步（后向递推，end_idx -> 0）：逐级汇总刚体惯性力/陀螺力矩与下游反作用螺旋
    float f_next[3] = {0.0f, 0.0f, 0.0f};
    float n_next[3] = {0.0f, 0.0f, 0.0f};

    for (int16_t i = static_cast<int16_t>(end_idx); i >= 0; --i)
    {
        const Struct_URDF_Joint &joint = Model->joints[i];

        // 牛顿方程（作用在质心）：F_i = m_i * a_com_i
        const float F_i[3] = {
            joint.mass * a_com[i][0],
            joint.mass * a_com[i][1],
            joint.mass * a_com[i][2],
        };

        // 欧拉方程（绕质心）：N_i = I_i * alpha_i [角惯性矩] + w_i x (I_i * w_i) [陀螺/科氏非线性力矩]
        float I_alpha[3];
        float I_omega[3];
        float w_cross_I_w[3];
        SymMat3_Mul_Vec3(joint.inertia, alpha[i], I_alpha);
        SymMat3_Mul_Vec3(joint.inertia, omega[i], I_omega);
        Vec3_Cross(omega[i], I_omega, w_cross_I_w);

        // 平移力矩定理：把质心合力 F_i 移至关节原点，附加力臂矩 com x F_i
        float com_cross_F[3];
        Vec3_Cross(joint.com, F_i, com_cross_F);

        float f_cur[3] = {F_i[0], F_i[1], F_i[2]};
        float n_cur[3] = {
            I_alpha[0] + w_cross_I_w[0] + com_cross_F[0],
            I_alpha[1] + w_cross_I_w[1] + com_cross_F[1],
            I_alpha[2] + w_cross_I_w[2] + com_cross_F[2],
        };

        if (i < static_cast<int16_t>(end_idx))
        {
            // 叠加子连杆回传的外力与外力矩：f_cur += R_child * f_next, n_cur += R_child * n_next + p_child x (R_child * f_next)
            const Struct_URDF_Joint &child_joint = Model->joints[i + 1];
            const float *R_child = R_rel[i + 1];

            float f_from_child[3];
            float n_from_child[3];
            float p_cross_f[3];
            Mat3_Mul_Vec3(R_child, f_next, f_from_child);
            Mat3_Mul_Vec3(R_child, n_next, n_from_child);
            Vec3_Cross(child_joint.xyz, f_from_child, p_cross_f);

            f_cur[0] += f_from_child[0];
            f_cur[1] += f_from_child[1];
            f_cur[2] += f_from_child[2];

            n_cur[0] += n_from_child[0] + p_cross_f[0];
            n_cur[1] += n_from_child[1] + p_cross_f[1];
            n_cur[2] += n_from_child[2] + p_cross_f[2];
        }

        if (joint.type != URDF_Joint_Type_FIXED)
        {
            // 沿当前关节运动轴方向点乘，取出电机/驱动器所需输出的关节力矩标量 (Nm)
            tau_tmp[joint.q_index] = Vec3_Dot(n_cur, joint.axis);
        }

        f_next[0] = f_cur[0];
        f_next[1] = f_cur[1];
        f_next[2] = f_cur[2];
        n_next[0] = n_cur[0];
        n_next[1] = n_cur[1];
        n_next[2] = n_cur[2];
    }

    return true;
}

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
