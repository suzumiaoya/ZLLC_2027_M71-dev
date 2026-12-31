/**
 * @file alg_urdf_dynamics.cpp
 * @author suzumiaoya
 * @brief Generic serial URDF inverse dynamics implementation (RNEA)
 * @version V1.1
 * @date 2026-12-30
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_urdf_dynamics.h"

using namespace urdf_math;

/* Private helpers -----------------------------------------------------------*/

namespace
{

/**
 * @brief 单连杆在自身坐标系下绕关节原点的净受力旋量 (f, n)
 *
 */
struct Body_Wrench
{
    float f[3]; // 净力 F_i = m_i * a_com_i (N)
    float n[3]; // 绕关节原点的净力矩 N_i = I_i*alpha_i + w_i x (I_i*w_i) + com_i x F_i (Nm)
};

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
 * @brief 校验模型指针并将 end_joint_idx 解析为有效截止关节下标
 *
 */
inline bool Validate_End_Idx(const Struct_URDF_Model *model,
                             uint8_t end_joint_idx,
                             uint8_t &end_idx_out)
{
    if (model == nullptr)
    {
        return false;
    }

    const uint8_t end_idx = (end_joint_idx == URDF_JOINT_END)
                                ? static_cast<uint8_t>(model->joint_num - 1U)
                                : end_joint_idx;
    if (end_idx >= model->joint_num)
    {
        return false;
    }

    end_idx_out = end_idx;
    return true;
}

/**
 * @brief 一次计算链上 0 ~ end_idx 各关节的父系到子系相对旋转矩阵 R_rel = R_fixed * R_axis(q_i)
 * @note
 *   - 前向递推将父系运动量旋入子系时使用 R_rel^T（Mat3_Transpose_Mul_Vec3）；
 *   - 后向递推将子系作用力/力矩旋回父系时使用 R_rel（Mat3_Mul_Vec3）。
 *
 */
bool Compute_Relative_Rotations(const Struct_URDF_Model *model,
                                const float *q,
                                uint8_t end_idx,
                                float R_rel[URDF_MAX_JOINTS][9])
{
    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];
        if (joint.type == URDF_Joint_Type_FIXED)
        {
            for (uint8_t k = 0U; k < 9U; ++k)
            {
                R_rel[i][k] = joint.R_fixed[k];
            }
            continue;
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
        Mat3_Mul(joint.R_fixed, Rj, R_rel[i]);
    }

    return true;
}

/**
 * @brief 前向特化（纯重力 G(q)）：omega = alpha = 0，仅逐级投影基座等效重力加速度 a_0 = -g_base
 *
 */
void Forward_Gravity(const Struct_URDF_Model *model,
                     const float R_rel[URDF_MAX_JOINTS][9],
                     const float gravity_base[3],
                     uint8_t end_idx,
                     Body_Wrench wrench[URDF_MAX_JOINTS])
{
    float a_p[3] = {-gravity_base[0], -gravity_base[1], -gravity_base[2]};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];

        float a_lin[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_p, a_lin);

        wrench[i].f[0] = joint.mass * a_lin[0];
        wrench[i].f[1] = joint.mass * a_lin[1];
        wrench[i].f[2] = joint.mass * a_lin[2];
        Vec3_Cross(joint.com, wrench[i].f, wrench[i].n);

        a_p[0] = a_lin[0];
        a_p[1] = a_lin[1];
        a_p[2] = a_lin[2];
    }
}

/**
 * @brief 前向特化（纯科氏与离心项 C(q, qd)*qd）：零重力、零关节角加速度 qdd = 0
 *
 */
bool Forward_Coriolis(const Struct_URDF_Model *model,
                      const float R_rel[URDF_MAX_JOINTS][9],
                      const float *qd,
                      uint8_t end_idx,
                      Body_Wrench wrench[URDF_MAX_JOINTS])
{
    float w_p[3] = {0.0f, 0.0f, 0.0f};
    float alpha_p[3] = {0.0f, 0.0f, 0.0f};
    float a_p[3] = {0.0f, 0.0f, 0.0f};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];

        float w_in[3];
        float alpha_in[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], w_p, w_in);
        Mat3_Transpose_Mul_Vec3(R_rel[i], alpha_p, alpha_in);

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
        float a_lin[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_origin_p, a_lin);

        float w_i[3] = {w_in[0], w_in[1], w_in[2]};
        float alpha_i[3] = {alpha_in[0], alpha_in[1], alpha_in[2]};
        if (joint.type != URDF_Joint_Type_FIXED)
        {
            const float qd_i = qd[joint.q_index];
            if (!std::isfinite(qd_i))
            {
                return false;
            }
            const float u_qd[3] = {
                joint.axis[0] * qd_i,
                joint.axis[1] * qd_i,
                joint.axis[2] * qd_i,
            };
            float w_cross_u[3];
            Vec3_Cross(w_in, u_qd, w_cross_u);

            w_i[0] += u_qd[0];
            w_i[1] += u_qd[1];
            w_i[2] += u_qd[2];
            alpha_i[0] += w_cross_u[0];
            alpha_i[1] += w_cross_u[1];
            alpha_i[2] += w_cross_u[2];
        }

        float alpha_cross_c[3];
        float w_cross_c[3];
        float w_cross_wc[3];
        Vec3_Cross(alpha_i, joint.com, alpha_cross_c);
        Vec3_Cross(w_i, joint.com, w_cross_c);
        Vec3_Cross(w_i, w_cross_c, w_cross_wc);

        const float a_com[3] = {
            a_lin[0] + alpha_cross_c[0] + w_cross_wc[0],
            a_lin[1] + alpha_cross_c[1] + w_cross_wc[1],
            a_lin[2] + alpha_cross_c[2] + w_cross_wc[2],
        };

        wrench[i].f[0] = joint.mass * a_com[0];
        wrench[i].f[1] = joint.mass * a_com[1];
        wrench[i].f[2] = joint.mass * a_com[2];

        float I_alpha[3];
        float I_omega[3];
        float w_cross_I_w[3];
        float com_cross_F[3];
        SymMat3_Mul_Vec3(joint.inertia, alpha_i, I_alpha);
        SymMat3_Mul_Vec3(joint.inertia, w_i, I_omega);
        Vec3_Cross(w_i, I_omega, w_cross_I_w);
        Vec3_Cross(joint.com, wrench[i].f, com_cross_F);

        wrench[i].n[0] = I_alpha[0] + w_cross_I_w[0] + com_cross_F[0];
        wrench[i].n[1] = I_alpha[1] + w_cross_I_w[1] + com_cross_F[1];
        wrench[i].n[2] = I_alpha[2] + w_cross_I_w[2] + com_cross_F[2];

        w_p[0] = w_i[0];
        w_p[1] = w_i[1];
        w_p[2] = w_i[2];
        alpha_p[0] = alpha_i[0];
        alpha_p[1] = alpha_i[1];
        alpha_p[2] = alpha_i[2];
        a_p[0] = a_lin[0];
        a_p[1] = a_lin[1];
        a_p[2] = a_lin[2];
    }

    return true;
}

/**
 * @brief 前向特化（纯惯性项 M(q)*qdd）：零重力、零角速度 omega = 0，省去全部向心与陀螺叉乘
 *
 */
bool Forward_Inertial(const Struct_URDF_Model *model,
                      const float R_rel[URDF_MAX_JOINTS][9],
                      const float *qdd,
                      uint8_t end_idx,
                      Body_Wrench wrench[URDF_MAX_JOINTS])
{
    float alpha_p[3] = {0.0f, 0.0f, 0.0f};
    float a_p[3] = {0.0f, 0.0f, 0.0f};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];

        float alpha_i[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], alpha_p, alpha_i);

        float alpha_cross_p[3];
        Vec3_Cross(alpha_p, joint.xyz, alpha_cross_p);
        const float a_origin_p[3] = {
            a_p[0] + alpha_cross_p[0],
            a_p[1] + alpha_cross_p[1],
            a_p[2] + alpha_cross_p[2],
        };
        float a_lin[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_origin_p, a_lin);

        if (joint.type != URDF_Joint_Type_FIXED)
        {
            const float qdd_i = qdd[joint.q_index];
            if (!std::isfinite(qdd_i))
            {
                return false;
            }
            alpha_i[0] += joint.axis[0] * qdd_i;
            alpha_i[1] += joint.axis[1] * qdd_i;
            alpha_i[2] += joint.axis[2] * qdd_i;
        }

        float alpha_cross_c[3];
        Vec3_Cross(alpha_i, joint.com, alpha_cross_c);
        const float a_com[3] = {
            a_lin[0] + alpha_cross_c[0],
            a_lin[1] + alpha_cross_c[1],
            a_lin[2] + alpha_cross_c[2],
        };

        wrench[i].f[0] = joint.mass * a_com[0];
        wrench[i].f[1] = joint.mass * a_com[1];
        wrench[i].f[2] = joint.mass * a_com[2];

        float I_alpha[3];
        float com_cross_F[3];
        SymMat3_Mul_Vec3(joint.inertia, alpha_i, I_alpha);
        Vec3_Cross(joint.com, wrench[i].f, com_cross_F);

        wrench[i].n[0] = I_alpha[0] + com_cross_F[0];
        wrench[i].n[1] = I_alpha[1] + com_cross_F[1];
        wrench[i].n[2] = I_alpha[2] + com_cross_F[2];

        alpha_p[0] = alpha_i[0];
        alpha_p[1] = alpha_i[1];
        alpha_p[2] = alpha_i[2];
        a_p[0] = a_lin[0];
        a_p[1] = a_lin[1];
        a_p[2] = a_lin[2];
    }

    return true;
}

/**
 * @brief 前向完整递推（G + C*qd + M*qdd）：供单趟合力矩 RNEA 重载使用
 *
 */
bool Forward_Full(const Struct_URDF_Model *model,
                  const float R_rel[URDF_MAX_JOINTS][9],
                  const float gravity_base[3],
                  const float *qd,
                  const float *qdd,
                  uint8_t end_idx,
                  Body_Wrench wrench[URDF_MAX_JOINTS])
{
    float w_p[3] = {0.0f, 0.0f, 0.0f};
    float alpha_p[3] = {0.0f, 0.0f, 0.0f};
    float a_p[3] = {-gravity_base[0], -gravity_base[1], -gravity_base[2]};

    for (uint8_t i = 0U; i <= end_idx; ++i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];

        float w_in[3];
        float alpha_in[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], w_p, w_in);
        Mat3_Transpose_Mul_Vec3(R_rel[i], alpha_p, alpha_in);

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
        float a_lin[3];
        Mat3_Transpose_Mul_Vec3(R_rel[i], a_origin_p, a_lin);

        float w_i[3] = {w_in[0], w_in[1], w_in[2]};
        float alpha_i[3] = {alpha_in[0], alpha_in[1], alpha_in[2]};
        if (joint.type != URDF_Joint_Type_FIXED)
        {
            const float qd_i = (qd != nullptr) ? qd[joint.q_index] : 0.0f;
            const float qdd_i = (qdd != nullptr) ? qdd[joint.q_index] : 0.0f;
            if (!std::isfinite(qd_i) || !std::isfinite(qdd_i))
            {
                return false;
            }
            const float u_qd[3] = {
                joint.axis[0] * qd_i,
                joint.axis[1] * qd_i,
                joint.axis[2] * qd_i,
            };
            float w_cross_u[3];
            Vec3_Cross(w_in, u_qd, w_cross_u);

            w_i[0] += u_qd[0];
            w_i[1] += u_qd[1];
            w_i[2] += u_qd[2];
            alpha_i[0] += w_cross_u[0] + joint.axis[0] * qdd_i;
            alpha_i[1] += w_cross_u[1] + joint.axis[1] * qdd_i;
            alpha_i[2] += w_cross_u[2] + joint.axis[2] * qdd_i;
        }

        float alpha_cross_c[3];
        float w_cross_c[3];
        float w_cross_wc[3];
        Vec3_Cross(alpha_i, joint.com, alpha_cross_c);
        Vec3_Cross(w_i, joint.com, w_cross_c);
        Vec3_Cross(w_i, w_cross_c, w_cross_wc);

        const float a_com[3] = {
            a_lin[0] + alpha_cross_c[0] + w_cross_wc[0],
            a_lin[1] + alpha_cross_c[1] + w_cross_wc[1],
            a_lin[2] + alpha_cross_c[2] + w_cross_wc[2],
        };

        wrench[i].f[0] = joint.mass * a_com[0];
        wrench[i].f[1] = joint.mass * a_com[1];
        wrench[i].f[2] = joint.mass * a_com[2];

        float I_alpha[3];
        float I_omega[3];
        float w_cross_I_w[3];
        float com_cross_F[3];
        SymMat3_Mul_Vec3(joint.inertia, alpha_i, I_alpha);
        SymMat3_Mul_Vec3(joint.inertia, w_i, I_omega);
        Vec3_Cross(w_i, I_omega, w_cross_I_w);
        Vec3_Cross(joint.com, wrench[i].f, com_cross_F);

        wrench[i].n[0] = I_alpha[0] + w_cross_I_w[0] + com_cross_F[0];
        wrench[i].n[1] = I_alpha[1] + w_cross_I_w[1] + com_cross_F[1];
        wrench[i].n[2] = I_alpha[2] + w_cross_I_w[2] + com_cross_F[2];

        w_p[0] = w_i[0];
        w_p[1] = w_i[1];
        w_p[2] = w_i[2];
        alpha_p[0] = alpha_i[0];
        alpha_p[1] = alpha_i[1];
        alpha_p[2] = alpha_i[2];
        a_p[0] = a_lin[0];
        a_p[1] = a_lin[1];
        a_p[2] = a_lin[2];
    }

    return true;
}

/**
 * @brief 统一后向递推（end_idx -> 0）：四条前向路径共用，汇总下游反作用旋量并投影到各关节运动轴
 *
 */
void Backward_Pass(const Struct_URDF_Model *model,
                   const float R_rel[URDF_MAX_JOINTS][9],
                   const Body_Wrench wrench[URDF_MAX_JOINTS],
                   uint8_t end_idx,
                   float tau_out[URDF_MAX_DOF])
{
    for (uint8_t i = 0U; i < URDF_MAX_DOF; ++i)
    {
        tau_out[i] = 0.0f;
    }

    float f_next[3] = {0.0f, 0.0f, 0.0f};
    float n_next[3] = {0.0f, 0.0f, 0.0f};

    for (int16_t i = static_cast<int16_t>(end_idx); i >= 0; --i)
    {
        const Struct_URDF_Joint &joint = model->joints[i];
        float f_cur[3] = {wrench[i].f[0], wrench[i].f[1], wrench[i].f[2]};
        float n_cur[3] = {wrench[i].n[0], wrench[i].n[1], wrench[i].n[2]};

        if (i < static_cast<int16_t>(end_idx))
        {
            const Struct_URDF_Joint &child_joint = model->joints[i + 1];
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
            tau_out[joint.q_index] = Vec3_Dot(n_cur, joint.axis);
        }

        f_next[0] = f_cur[0];
        f_next[1] = f_cur[1];
        f_next[2] = f_cur[2];
        n_next[0] = n_cur[0];
        n_next[1] = n_cur[1];
        n_next[2] = n_cur[2];
    }
}

} // namespace

/* Function prototypes -------------------------------------------------------*/

void Class_URDF_Dynamics::Init(const Struct_URDF_Model *model)
{
    Model = nullptr;
    Gravity_Base[0] = 0.0f;
    Gravity_Base[1] = 0.0f;
    Gravity_Base[2] = DEFAULT_GRAVITY_Z;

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
                               uint8_t end_joint_idx) const
{
    uint8_t end_idx = 0U;
    if ((tau_out == nullptr) || !Validate_End_Idx(Model, end_joint_idx, end_idx))
    {
        return false;
    }

    float R_rel[URDF_MAX_JOINTS][9];
    if (!Compute_Relative_Rotations(Model, q, end_idx, R_rel))
    {
        return false;
    }

    Body_Wrench wrench[URDF_MAX_JOINTS];
    if ((qd == nullptr) && (qdd == nullptr))
    {
        Forward_Gravity(Model, R_rel, Gravity_Base, end_idx, wrench);
    }
    else if (!Forward_Full(Model, R_rel, Gravity_Base, qd, qdd, end_idx, wrench))
    {
        return false;
    }

    // 先写入临时缓冲，求解全部成功后再写回 tau_out，防止失败时部分覆写
    float tau_tmp[URDF_MAX_DOF];
    Backward_Pass(Model, R_rel, wrench, end_idx, tau_tmp);

    for (uint8_t i = 0U; i < Model->dof; ++i)
    {
        tau_out[i] = tau_tmp[i];
    }

    return true;
}

bool Class_URDF_Dynamics::RNEA(const float *q,
                               const float *qd,
                               const float *qdd,
                               Struct_URDF_Dynamics_Result *result,
                               uint8_t end_joint_idx) const
{
    uint8_t end_idx = 0U;
    if ((result == nullptr) || !Validate_End_Idx(Model, end_joint_idx, end_idx))
    {
        return false;
    }

    float R_rel[URDF_MAX_JOINTS][9];
    if (!Compute_Relative_Rotations(Model, q, end_idx, R_rel))
    {
        return false;
    }

    Struct_URDF_Dynamics_Result tmp = {};
    Body_Wrench wrench[URDF_MAX_JOINTS];

    Forward_Gravity(Model, R_rel, Gravity_Base, end_idx, wrench);
    Backward_Pass(Model, R_rel, wrench, end_idx, tmp.gravity);

    if (qd != nullptr)
    {
        if (!Forward_Coriolis(Model, R_rel, qd, end_idx, wrench))
        {
            return false;
        }
        Backward_Pass(Model, R_rel, wrench, end_idx, tmp.coriolis);
    }

    if (qdd != nullptr)
    {
        if (!Forward_Inertial(Model, R_rel, qdd, end_idx, wrench))
        {
            return false;
        }
        Backward_Pass(Model, R_rel, wrench, end_idx, tmp.inertial);
    }

    for (uint8_t i = 0U; i < Model->dof; ++i)
    {
        tmp.total[i] = tmp.gravity[i] + tmp.coriolis[i] + tmp.inertial[i];
    }

    *result = tmp;
    return true;
}

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
