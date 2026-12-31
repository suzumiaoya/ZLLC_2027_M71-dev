#ifndef CRT_ARM_H
#define CRT_ARM_H

#include "alg_dob.h"
#include "alg_fsm.h"
#include "alg_traj_planner.h"
#include "alg_urdf_dynamics.h"
#include "crt_arm_kinematics.h"
#include "crt_gripper.h"
#include "dvc_dmmotor.h"

/**
 * @brief 机械臂控制类型
 *
 */
enum Enum_RoboticArm_Control_Type : uint8_t {
    RoboticArm_Control_Type_DISABLE = 0, // 失能模式，所有电机均不使能
    RoboticArm_Control_Type_FREEDRIVE,   // 自由拖动模式，零刚度阻尼与重力补偿悬停
    RoboticArm_Control_Type_POSITION,    // 位置控制模式，轨迹规划 + MIT 位置跟踪 + 前馈力矩
};

/**
 * @brief 机械臂关节枚举
 *
 */
enum Enum_RoboticArm_Joint : uint8_t {
    RoboticArm_Joint_J1 = 0, // Yaw
    RoboticArm_Joint_J2,     // Pitch
    RoboticArm_Joint_J3,     // Pitch
    RoboticArm_Joint_J4,     // Roll
    RoboticArm_Joint_J5,     // Pitch
    RoboticArm_Joint_J6,     // Roll（差动无限旋转夹爪）
    RoboticArm_Joint_NUM,    // 关节数量
};

/**
 * @brief 增量式 S2325 单轴校准状态机状态编号（配合 Class_FSM 使用）
 *
 */
enum Enum_Joint_S2325_Cali_Status : uint8_t {
    Joint_S2325_Cali_Status_IDLE = 0,     // 未校准 / 掉线清零后待机
    Joint_S2325_Cali_Status_SEARCHING,    // 正向寻找机械硬限位并检测堵转
    Joint_S2325_Cali_Status_RETURN_ZERO,  // 已标定零偏，正在回中（0.0f）
    Joint_S2325_Cali_Status_DONE,         // 已校准且回中完成
    Joint_S2325_Cali_Status_TIMEOUT,      // 搜索超时（本轴失能）
    Joint_S2325_Cali_Status_NUM,
};

/**
 * @brief 机械臂整臂校准协调状态机状态编号（配合 Class_FSM 使用）
 *
 */
enum Enum_RoboticArm_Cali_Status : uint8_t {
    RoboticArm_Cali_Status_WAIT_START = 0, // 等待 J1~J5 全部在线
    RoboticArm_Cali_Status_PREPARE_J2_J3,  // J1 锁当前角，J2 -> +30°、J3 -> -30°（5° 阈值）
    RoboticArm_Cali_Status_CALIBRATING,    // J4/J5 同时校准并回中（2° 阈值）
    RoboticArm_Cali_Status_DONE,           // 校准成功，进入正常控制
    RoboticArm_Cali_Status_FAILED,         // 校准失败（有轴超时），整臂失能，切回 DISABLE 后可重试
    RoboticArm_Cali_Status_NUM,
};

/**
 * @brief 增量式 S2325 单轴校准参数与运行观测数据（输出轴/关节侧单位）
 *
 */
struct Struct_Joint_S2325_Cali {
    // 可调标定参数（可在调试器 Watch 中直接修改标定）
    float Cali_Kp = 4.5f;                                   // MIT 寻限位刚度，Nm/rad
    float Cali_Kd = 1.5f;                                   // MIT 寻限位阻尼，Nm·s/rad
    float Lead_Radian = 0.32f;                              // 虚拟超前角（关节侧正方向），rad
    float Locked_Torque = 1.05f;                            // 堵转扭矩阈值，Nm
    float Locked_Omega = 0.05f;                             // 堵转角速度阈值，rad/s（VMAX=20 时 1 LSB≈0.0098，留约 5 LSB 余量）
    uint32_t Startup_Blank_Ms = 100U;                       // 启动消隐时间，避免初始激励误判堵转，ms
    uint16_t Confirm_Count = 30U;                           // 堵转连续判定计数（2ms 周期下 30 次 = 60ms）
    uint16_t Decay_Step = 4U;                               // 不满足堵转条件时每次递减步长
    uint32_t Timeout_Ms = 25000U;                           // 正向找限位超时时间，ms
    float Return_Zero_Tolerance_Radian = 2.0f * DEG_TO_RAD; // 回中到位阈值，rad

    // 运行态与调试观测字段
    float Zero_Offset = 0.0f;                               // 电机输出轴侧零点偏置：Joint_Rad = Scale * (Motor_Angle - Zero_Offset)
    uint16_t Locked_Cnt = 0;                                // 堵转防抖计数器
    float Now_Torque = 0.0f;                                // 实时反馈扭矩（输出轴侧），Nm
    float Peak_Torque = 0.0f;                               // 本轮校准期间最大正向扭矩（输出轴侧），Nm
};

/**
 * @brief 单轴参考速度平滑摩擦前馈参数（关节侧单位，公开便于 Watch 在线调试）
 *
 */
struct Struct_Joint_Friction_Param {
    float Coulomb_Torque = 0.0f;  // 参考速度库仑摩擦前馈幅值（建议取实测的 75%），Nm
    float Viscous_Coeff = 0.0f;   // 粘性阻尼摩擦前馈系数，Nm·s/rad
    float Smooth_Omega = 0.05f;   // tanh 平滑过渡角速度，rad/s
    bool Enable = true;           // 摩擦前馈总开关
};

/**
 * @brief Specialized, 机械臂通用达妙单电机关节基类（关节换算/限位 + 内置 MIT 增益与轨迹规划器）
 *
 */
class Class_Joint_DM_Motor : public Class_DM_Motor
{
public:
    // 单轴在线位置规划器、摩擦前馈参数与动量扰动观测器（公开便于 Watch 调试与更新）
    Class_Pos_Planner Planner;
    Struct_Joint_Friction_Param Friction;
    Class_Momentum_DOB DOB;

    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
              float __Omega_Max, float __Torque_Max, float __Angle_Max,
              float joint_min_rad, float joint_max_rad, float motor_to_joint_scale);
    void Init_MIT(float kp_pos, float kd_pos, float kd_freedrive = 0.0f);
    void Init_Friction(float coulomb_torque, float viscous_coeff = 0.0f, float smooth_omega = 0.05f, bool enable = true);
    void Init_DOB(float omega_o, float omega_f, float nominal_inertia,
                  float max_torque, float gain = 0.85f, bool enable = true);
    void Init_Planner(float v_max, float a_max, float j_max, float kp_pos);
    void TIM_Process_PeriodElapsedCallback() override;

    virtual void Set_Joint_Target_Radian(float target_joint_radian);
    void Set_Joint_Target_Omega(float target_joint_omega);
    void Set_Joint_Target_Torque(float target_joint_torque);
    void Set_Kp_Pos(float kp_pos) { Kp_Pos = kp_pos; }
    void Set_Kd_Pos(float kd_pos) { Kd_Pos = kd_pos; }
    void Set_Kd_Freedrive(float kd_freedrive) { Kd_Freedrive = kd_freedrive; }
    void Set_Gravity_Comp_Gain(float gain) { Gravity_Comp_Gain = gain; }

    // 以下为轻量包装函数，用于收拢单轴规划、MIT 参数设置与清零失能操作，避免上层控制函数过于冗长、提高可读性
    void Reset_Planner();
    void Disable();
    float Compute_Friction_Torque(float ref_vel_rad_s) const;
    void Control_Position(float pos_rad, float vel_rad_s, float gravity_torque = 0.0f,
                          float dynamic_torque = 0.0f, bool use_dob = true);
    void Control_Freedrive(float gravity_torque = 0.0f);

    virtual float Get_Joint_Radian() { return Motor_To_Joint_Scale * Get_Now_Angle(); }
    float Get_Joint_Omega() { return Motor_To_Joint_Scale * Get_Now_Omega(); }
    float Get_Joint_Min_Radian() const { return Joint_Min_Radian; }
    float Get_Joint_Max_Radian() const { return Joint_Max_Radian; }
    float Get_Kp_Pos() const { return Kp_Pos; }
    float Get_Kd_Pos() const { return Kd_Pos; }
    float Get_Kd_Freedrive() const { return Kd_Freedrive; }
    float Get_Gravity_Comp_Gain() const { return Gravity_Comp_Gain; }

protected:
    float Joint_Min_Radian = 0.0f;
    float Joint_Max_Radian = 0.0f;
    float Motor_To_Joint_Scale = 1.0f;
    float Kp_Pos = 0.0f;
    float Kd_Pos = 0.0f;
    float Kd_Freedrive = 0.0f;
    float Gravity_Comp_Gain = 1.0f;
};

/**
 * @brief Specialized, 机械臂 S2325 系列单电机增量关节类（在通用关节基类上增加单轴校准 FSM 与零偏换算）
 *
 */
class Class_Joint_DM_S2325 : public Class_Joint_DM_Motor
{
public:
    // 单轴校准状态机与标定观测数据（公开便于 Watch 调试）
    Class_FSM Cali_FSM;
    Struct_Joint_S2325_Cali Cali;

    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
              float __Omega_Max, float __Torque_Max, float __Angle_Max,
              float joint_min_rad, float joint_max_rad, float motor_to_joint_scale, uint32_t cali_timeout_ms);

    // 供外部调用的校准入口与掉线监测
    void Update_Disconnect_Check();
    void Start_Calibration();
    void Reset_Calibration();
    void Step_Calibration(uint32_t period_ms, float ff_torque = 0.0f);

    void Set_Joint_Target_Radian(float target_joint_radian) override;
    float Get_Joint_Radian() override;

    Enum_Joint_S2325_Cali_Status Get_Calibration_Status()
    {
        return static_cast<Enum_Joint_S2325_Cali_Status>(Cali_FSM.Get_Now_Status_Serial());
    }
    bool Is_Calibrated() { return Get_Calibration_Status() == Joint_S2325_Cali_Status_DONE; }
};


/**
 * @brief Specialized, 机械臂 J6 旋转夹爪关节类（在纯净 Class_Gripper 外层承担 URDF 对齐与零偏换算）
 *
 */
class Class_Joint_Gripper : public Class_Gripper
{
public:
    void Init(float roll_sign = 1.0f, float zero_offset_rad = 0.0f);
    void Set_Joint_Target_Radian(float target_joint_radian, float max_joint_omega = 5.0f);
    void Set_Joint_Target_Radian_Delta(float delta_joint_radian, float max_joint_omega = 5.0f);
    void Set_Joint_Target_Omega(float max_joint_omega);
    void Disable();
    void Control_Position();
    void Control_Freedrive();
    float Get_Joint_Target_Radian() const;
    float Get_Joint_Radian() const;
    float Get_Joint_Omega() const;

private:
    float Roll_Sign = 1.0f;
    float Joint_Zero_Offset = 0.0f;
};


/**
 * @brief Specialized, 机械臂类
 *
 */
class Class_RoboticArm
{
public:
    // 成员关节电机与末端夹爪
    Class_Joint_DM_Motor J1_Yaw_4340;
    Class_Joint_DM_Motor J2_Pitch_8009P;
    Class_Joint_DM_Motor J3_Pitch_4340;
    Class_Joint_DM_S2325 J4_Roll_2325;
    Class_Joint_DM_S2325 J5_Pitch_2325;
    Class_Joint_Gripper Gripper;

    // 整臂校准协调状态机、运动学与逆动力学解算器（公开便于 Watch 调试与外部调用）
    Class_FSM Calibration_FSM;
    Class_RoboticArm_Kinematics Kinematics;
    Class_URDF_Dynamics Dynamics;

    void Init();
    void TIM_Calculate_PeriodElapsedCallback();

    void Set_RoboticArm_Control_Type(Enum_RoboticArm_Control_Type __RoboticArm_Control_Type);
    void Set_TCP_Payload_Enabled(bool enabled);
    bool Get_TCP_Payload_Enabled() const { return TCP_Payload_Enabled; }
    void Set_Gripper_Clamp_Command(Enum_Gripper_Clamp_Command __Gripper_Clamp_Command);
    void Set_Target_Joint_Radian(Enum_RoboticArm_Joint joint, float __Target_Radian);
    void Set_Target_Joint_Radian_Delta(Enum_RoboticArm_Joint joint, float __Delta_Radian);
    void Set_Target_Joint_Omega(Enum_RoboticArm_Joint joint, float __Target_Omega);
    float Get_Target_Joint_Radian(Enum_RoboticArm_Joint joint) const;
    float Get_Now_Joint_Radian(Enum_RoboticArm_Joint joint) const;
    const Struct_URDF_Pose &Get_Now_TCP_Pose() const { return Now_TCP_Pose; }

    bool Get_RoboticArm_Initialized() const { return RoboticArm_Initialized; }
    Enum_RoboticArm_Cali_Status Get_Calibration_Status()
    {
        return static_cast<Enum_RoboticArm_Cali_Status>(Calibration_FSM.Get_Now_Status_Serial());
    }

private:
    static constexpr uint8_t DM_Joint_Count = RoboticArm_Joint_J6;

    void Update_Feedback();
    void Update_Dynamics_Torque();
    void Disable_Controlled_Joints();
    void Hold_Cali_Prepare_Pose();
    void Update_Calibration_FSM();
    void Control_Position();
    void Control_Freedrive();
    void Output();

    // 五个独立达妙关节的基类指针表，用于统一循环遍历（J1~J5）
    Class_Joint_DM_Motor *DM_Joints[DM_Joint_Count] = {
        &J1_Yaw_4340,
        &J2_Pitch_8009P,
        &J3_Pitch_4340,
        &J4_Roll_2325,
        &J5_Pitch_2325,
    };

    // 机械臂控制类型
    Enum_RoboticArm_Control_Type RoboticArm_Control_Type = RoboticArm_Control_Type_DISABLE;
    // 机械臂整体初始化状态（J4/J5 均校准完成后置 true）
    bool RoboticArm_Initialized = false;
    // 末端 TCP 负载开关、0.25s 平滑混合系数与分项逆动力学前馈力矩（Nm，Watch 一次查看四项）
    bool TCP_Payload_Enabled = false;
    float Payload_Alpha = 0.0f;
    Struct_URDF_Dynamics_Result Dynamics_Torque = {};
    // 校准前置阶段锁存的 J1 角度（不覆写外部 Target_Joint_Radian）
    float Cali_Prepare_J1_Radian = 0.0f;

    // 机械臂外部目标角度和角速度（J1~J5 目标角由本类维护，J6 目标角直通 Gripper）
    float Target_Joint_Radian[DM_Joint_Count] = {0};
    float Target_Joint_Omega[RoboticArm_Joint_NUM] = {0};
    // 机械臂各关节当前实际角度和角速度
    float Now_Joint_Radian[RoboticArm_Joint_NUM] = {0};
    float Now_Joint_Omega[RoboticArm_Joint_NUM] = {0};
    // 实时正运动学解算的末端 TCP 位姿（供调试观测）
    Struct_URDF_Pose Now_TCP_Pose = {};
};

#endif
