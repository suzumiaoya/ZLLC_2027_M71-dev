/**
 * @file alg_urdf_dynamics.h
 * @author suzumiaoya
 * @brief Generic serial URDF inverse dynamics via RNEA (mechanism-agnostic, no HAL/CMSIS deps)
 * @version V1.1
 * @date 2026-12-30
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef ALG_URDF_DYNAMICS_H
#define ALG_URDF_DYNAMICS_H

/* Includes ------------------------------------------------------------------*/

#include "alg_urdf_kinematics.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 逆动力学 RNEA 分项结果（单位：Nm，有效长度为 Model->dof，其余位为 0）
 *
 */
struct Struct_URDF_Dynamics_Result
{
    float gravity[URDF_MAX_DOF];  // 纯重力项 G(q)
    float coriolis[URDF_MAX_DOF]; // 纯科氏与离心项 C(q, qd) * qd
    float inertial[URDF_MAX_DOF]; // 纯惯性加速度项 M(q) * qdd
    float total[URDF_MAX_DOF];    // 合成力矩 G(q) + C(q, qd)*qd + M(q)*qdd
};

/**
 * @brief Generic, 通用 URDF 串联机构逆动力学解算类（基于牛顿-欧拉递推 RNEA，无状态求解）
 * @note
 *   - 提供一对 const RNEA 重载：仅需合力矩时走单趟标量数组重载，需分项查看/独立缩放时走结构体结果重载；
 *   - 坐标系约定：与 Class_URDF_Kinematics 共用同一 URDF 模型（base_link 为第 0 号关节父连杆）；
 *   - 力矩符号约定：输出关节驱动侧维持运动/平衡重力所需施加的广义力矩 (Nm)，沿各关节局部 +axis 方向为正，
 *     与 MuJoCo mj_rne(m, d, flg_acc, qfrc) 完全一致。
 *
 */
class Class_URDF_Dynamics
{
public:
    static constexpr float DEFAULT_GRAVITY_Z = -9.80665f; // 默认 base_link Z 轴竖直向上，重力沿 -Z (m/s^2)

    ~Class_URDF_Dynamics() = default;

    /**
     * @brief 绑定通用 URDF 模型并将基座重力向量重置为默认 {0, 0, -9.80665f}
     *
     * @param model URDF 模型指针（须包含有效连杆质量/质心/惯量，生命周期需覆盖本对象使用期）
     */
    void Init(const Struct_URDF_Model *model);

    /**
     * @brief 设置 base_link 坐标系下的重力加速度向量 (m/s^2)
     *
     * @param g_base 重力向量 [gx, gy, gz]（如基座水平且 Z 向上时为 {0, 0, -9.80665f}）；空指针或含 NaN/Inf 时忽略
     */
    void Set_Gravity(const float g_base[3]);

    /**
     * @brief 读取当前设置的 base_link 重力加速度向量 (m/s^2)
     *
     * @param g_base_out 输出缓冲区 [gx, gy, gz]
     */
    void Get_Gravity(float g_base_out[3]) const;

    /**
     * @brief 单趟牛顿-欧拉逆动力学解算：tau_out = M(q)*qdd + C(q,qd)*qd + G(q)
     *
     * @param q             关节位置数组 (rad)，长度 >= Model->dof（若链上含活动关节则必传）
     * @param qd            关节速度数组 (rad/s)，传 nullptr 视作全 0；与 qdd 同为 nullptr 时走纯重力轻量化分支
     * @param qdd           关节加速度数组 (rad/s^2)，传 nullptr 视作全 0
     * @param tau_out       输出关节驱动力矩数组 (Nm)，长度 >= Model->dof；求解失败时保持原值不变
     * @param end_joint_idx 截止关节下标（含，默认 URDF_JOINT_END 表示整条链）；传入中间关节可裁剪末端负载连杆
     * @return true         解算成功，结果已写入 tau_out
     * @return false        未 Init / 指针非法 / 下标越界 / 输入含 NaN 或 Inf
     */
    bool RNEA(const float *q,
              const float *qd,
              const float *qdd,
              float *tau_out,
              uint8_t end_joint_idx = URDF_JOINT_END) const;

    /**
     * @brief 分项牛顿-欧拉逆动力学解算：复用一次相对旋转矩阵，按 qd/qdd 自动短路跳过零项并输出四项结果
     *
     * @param q             关节位置数组 (rad)，长度 >= Model->dof（若链上含活动关节则必传）
     * @param qd            关节速度数组 (rad/s)，传 nullptr 跳过科氏项并置 0
     * @param qdd           关节加速度数组 (rad/s^2)，传 nullptr 跳过惯性项并置 0
     * @param result        输出分项结果结构体（gravity / coriolis / inertial / total）；求解失败时保持原值不变
     * @param end_joint_idx 截止关节下标（含，默认 URDF_JOINT_END 表示整条链）
     * @return true         解算成功，结果已原子写入 *result
     * @return false        未 Init / 指针非法 / 下标越界 / 输入含 NaN 或 Inf
     */
    bool RNEA(const float *q,
              const float *qd,
              const float *qdd,
              Struct_URDF_Dynamics_Result *result,
              uint8_t end_joint_idx = URDF_JOINT_END) const;

    const Struct_URDF_Model *Get_Model() const { return Model; }
    uint8_t Get_DOF() const { return (Model != nullptr) ? Model->dof : 0U; }
    uint8_t Get_Joint_Num() const { return (Model != nullptr) ? Model->joint_num : 0U; }

private:
    const Struct_URDF_Model *Model = nullptr;
    float Gravity_Base[3] = {0.0f, 0.0f, DEFAULT_GRAVITY_Z}; // base_link 系重力加速度 (m/s^2)
};

#endif // ALG_URDF_DYNAMICS_H

/************************ COPYRIGHT(C) ZLLC 2027 ******************************/
