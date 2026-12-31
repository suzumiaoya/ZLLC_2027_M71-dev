/**
 * @file crt_arm.cpp
 * @author hsl
 * @brief 机械臂
 * @version V1.1
 * @date 2027-11-17 27赛季定稿
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_arm.h"
#include "drv_math.h"
#include <math.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

static constexpr uint32_t Control_Period_Ms = 2U;                         // 交互层每 2ms 调用一次
static constexpr float Control_Period_S = 0.002f;                         // 2ms 控制周期，s

static constexpr float Default_Gripper_Joint_Omega = 2.5f;                // 正常模式 J6 夹爪默认最大速度，rad/s
static constexpr float Payload_Ramp_Time_S = 0.25f;                       // TCP 负载切换线性渐变时长，s
static constexpr uint8_t Empty_Gripper_End_Joint_Idx = RoboticArm_Joint_J6; // 空载重力解算截止关节下标（含 J6，不含 TCP_Link）
static constexpr float Cali_Prepare_J2_Radian = 30.0f * DEG_TO_RAD;       // +30°
static constexpr float Cali_Prepare_J3_Radian = -30.0f * DEG_TO_RAD;      // -30°
static constexpr float Cali_Prepare_Omega = 0.5f;                         // 前置移位速度上限，rad/s
static constexpr float Cali_Prepare_Tolerance_Radian = 5.0f * DEG_TO_RAD; // 前置到位阈值 5°
static constexpr uint32_t Cali_J4_Timeout_Ms = 25000U;                    // J4 满行程 5.24 rad / 0.25 rad/s + 余量
static constexpr uint32_t Cali_J5_Timeout_Ms = 16000U;                    // J5 满行程 3.14 rad / 0.25 rad/s + 余量

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

void Class_Joint_DM_Motor::Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
                                float __Omega_Max, float __Torque_Max, float __Angle_Max,
                                float joint_min_rad, float joint_max_rad, float motor_to_joint_scale)
{
    Class_DM_Motor::Init(hcan, __CAN_ID, __Control_Method, __Omega_Max, __Torque_Max, __Angle_Max);
    Joint_Min_Radian = joint_min_rad;
    Joint_Max_Radian = joint_max_rad;
    Motor_To_Joint_Scale = motor_to_joint_scale;
}

void Class_Joint_DM_Motor::Init_MIT(float kp_pos, float kd_pos, float kd_freedrive)
{
    Kp_Pos = kp_pos;
    Kd_Pos = kd_pos;
    Kd_Freedrive = kd_freedrive;
}

void Class_Joint_DM_Motor::Init_Friction(float coulomb_torque, float viscous_coeff, float smooth_omega, bool enable)
{
    Friction.Coulomb_Torque = (coulomb_torque > 0.0f) ? coulomb_torque : 0.0f;
    Friction.Viscous_Coeff = (viscous_coeff > 0.0f) ? viscous_coeff : 0.0f;
    Friction.Smooth_Omega = (smooth_omega > 1e-3f) ? smooth_omega : 1e-3f;
    Friction.Enable = enable;
}

void Class_Joint_DM_Motor::Init_DOB(float omega_o, float omega_f, float nominal_inertia,
                                    float max_torque, float gain, bool enable)
{
    DOB.Init(omega_o, omega_f, nominal_inertia, max_torque, gain, enable);
}

float Class_Joint_DM_Motor::Compute_Friction_Torque(float ref_vel_rad_s) const
{
    if (!Friction.Enable || (Friction.Coulomb_Torque <= 0.0f && Friction.Viscous_Coeff <= 0.0f))
    {
        return 0.0f;
    }
    const float v_s = (Friction.Smooth_Omega > 1e-3f) ? Friction.Smooth_Omega : 1e-3f;
    return Friction.Coulomb_Torque * tanhf(ref_vel_rad_s / v_s) + Friction.Viscous_Coeff * ref_vel_rad_s;
}

void Class_Joint_DM_Motor::Init_Planner(float v_max, float a_max, float j_max, float kp_pos)
{
    Planner.Init(v_max, a_max, j_max, kp_pos, Joint_Min_Radian, Joint_Max_Radian, true);
}

void Class_Joint_DM_Motor::TIM_Process_PeriodElapsedCallback()
{
    Pack_Control_Frame(Target_Angle, Target_Omega, Target_Torque, MIT_K_P, MIT_K_D);
}

void Class_Joint_DM_Motor::Set_Joint_Target_Radian(float target_joint_radian)
{
    Math_Constrain(&target_joint_radian, Joint_Min_Radian, Joint_Max_Radian);
    Set_Target_Angle(target_joint_radian / Motor_To_Joint_Scale);
}

void Class_Joint_DM_Motor::Set_Joint_Target_Omega(float target_joint_omega)
{
    Set_Target_Omega(target_joint_omega / Motor_To_Joint_Scale);
}

void Class_Joint_DM_Motor::Set_Joint_Target_Torque(float target_joint_torque)
{
    Set_Target_Torque(target_joint_torque * Motor_To_Joint_Scale);
}

void Class_Joint_DM_Motor::Reset_Planner()
{
    Planner.Reset(Get_Joint_Radian(), 0.0f, 0.0f);
}

void Class_Joint_DM_Motor::Disable()
{
    DOB.Reset(Get_Joint_Omega(), 0.0f);
    Set_DM_Control_Status(DM_Motor_Control_Status_DISABLE);
    Set_MIT_K_P(0.0f);
    Set_MIT_K_D(0.0f);
    Set_Target_Angle(0.0f);
    Set_Target_Omega(0.0f);
    Set_Target_Torque(0.0f);
}

void Class_Joint_DM_Motor::Control_Position(float pos_rad, float vel_rad_s, float gravity_torque,
                                            float dynamic_torque, bool use_dob)
{
    Math_Constrain(&pos_rad, Joint_Min_Radian, Joint_Max_Radian);
    Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
    Set_Joint_Target_Radian(pos_rad);
    Set_Joint_Target_Omega(vel_rad_s);
    const float friction_ff = Compute_Friction_Torque(vel_rad_s);
    float dob_ff = 0.0f;
    if (use_dob)
    {
        // Kp_Pos/Kd_Pos 为电机轴 MIT 增益，折算到关节输出轴需除以 Motor_To_Joint_Scale^2
        const float now_q = Get_Joint_Radian();
        const float now_qd = Get_Joint_Omega();
        const float inv_s2 = 1.0f / (Motor_To_Joint_Scale * Motor_To_Joint_Scale);
        const float tau_pd = (Kp_Pos * inv_s2) * (pos_rad - now_q) +
                             (Kd_Pos * inv_s2) * (vel_rad_s - now_qd);
        dob_ff = DOB.Update(tau_pd, now_qd, vel_rad_s, Control_Period_S);
    }
    else
    {
        DOB.Reset(Get_Joint_Omega(), vel_rad_s);
    }
    Set_Joint_Target_Torque(gravity_torque * Gravity_Comp_Gain + dynamic_torque + friction_ff + dob_ff);
    Set_MIT_K_P(Kp_Pos);
    Set_MIT_K_D(Kd_Pos);
}

void Class_Joint_DM_Motor::Control_Freedrive(float gravity_torque)
{
    Reset_Planner();
    DOB.Reset(Get_Joint_Omega(), 0.0f);
    Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
    Set_Joint_Target_Radian(Get_Joint_Radian());
    Set_Joint_Target_Omega(0.0f);
    Set_Joint_Target_Torque(gravity_torque * Gravity_Comp_Gain);
    Set_MIT_K_P(0.0f);
    Set_MIT_K_D(Kd_Freedrive);
}

void Class_Joint_DM_S2325::Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
                                float __Omega_Max, float __Torque_Max, float __Angle_Max,
                                float joint_min_rad, float joint_max_rad, float motor_to_joint_scale, uint32_t cali_timeout_ms)
{
    Class_Joint_DM_Motor::Init(hcan, __CAN_ID, __Control_Method, __Omega_Max, __Torque_Max, __Angle_Max,
                               joint_min_rad, joint_max_rad, motor_to_joint_scale);

    Cali = Struct_Joint_S2325_Cali{};
    Cali.Timeout_Ms = cali_timeout_ms;
    Cali_FSM.Init(Joint_S2325_Cali_Status_NUM, Joint_S2325_Cali_Status_IDLE);
}

void Class_Joint_DM_S2325::Update_Disconnect_Check()
{
    Cali.Now_Torque = Get_Now_Torque();

    if (Get_DM_Motor_Status() != DM_Motor_Status_ENABLE)
    {
        // 增量式编码器通信断开视为可能下电：失能并清零校准态，由外部决定何时重校。
        Reset_Calibration();
    }
}

void Class_Joint_DM_S2325::Start_Calibration()
{
    Cali.Zero_Offset = 0.0f;
    Cali.Locked_Cnt = 0;
    Cali.Peak_Torque = 0.0f;
    Cali_FSM.Set_Status(Joint_S2325_Cali_Status_SEARCHING);
}

void Class_Joint_DM_S2325::Reset_Calibration()
{
    Disable();
    Cali.Zero_Offset = 0.0f;
    Cali.Locked_Cnt = 0;
    Cali.Peak_Torque = 0.0f;
    if (Get_Calibration_Status() != Joint_S2325_Cali_Status_IDLE)
    {
        Cali_FSM.Set_Status(Joint_S2325_Cali_Status_IDLE);
    }
}

void Class_Joint_DM_S2325::Set_Joint_Target_Radian(float target_joint_radian)
{
    Math_Constrain(&target_joint_radian, Joint_Min_Radian, Joint_Max_Radian);
    Set_Target_Angle(target_joint_radian / Motor_To_Joint_Scale + Cali.Zero_Offset);
}

float Class_Joint_DM_S2325::Get_Joint_Radian()
{
    const Enum_Joint_S2325_Cali_Status status = Get_Calibration_Status();
    const bool has_offset = (status == Joint_S2325_Cali_Status_RETURN_ZERO) ||
                            (status == Joint_S2325_Cali_Status_DONE);
    return Motor_To_Joint_Scale * (Get_Now_Angle() - (has_offset ? Cali.Zero_Offset : 0.0f));
}

void Class_Joint_DM_S2325::Step_Calibration(uint32_t period_ms, float ff_torque)
{
    const uint8_t status = Cali_FSM.Get_Now_Status_Serial();
    Cali_FSM.Status[status].Time += period_ms;

    switch (static_cast<Enum_Joint_S2325_Cali_Status>(status))
    {
        case Joint_S2325_Cali_Status_SEARCHING:
        {
            if (Cali_FSM.Status[status].Time >= Cali.Timeout_Ms)
            {
                Cali.Locked_Cnt = 0;
                Disable();
                Cali_FSM.Set_Status(Joint_S2325_Cali_Status_TIMEOUT);
                break;
            }

            // MIT 虚拟超前角柔顺顶向正向硬限位，避免高刚度撞击
            DOB.Reset(Get_Joint_Omega(), 0.0f);
            Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
            Set_Target_Angle(Get_Now_Angle() + Cali.Lead_Radian / Motor_To_Joint_Scale);
            Set_Target_Omega(0.0f);
            Set_Target_Torque(0.0f);
            Set_MIT_K_P(Cali.Cali_Kp);
            Set_MIT_K_D(Cali.Cali_Kd);

            const float dir_sign = (Motor_To_Joint_Scale >= 0.0f) ? 1.0f : -1.0f;
            const float forward_torque = dir_sign * Get_Now_Torque();
            const float abs_omega = fabsf(Get_Now_Omega());
            if (forward_torque > Cali.Peak_Torque)
            {
                Cali.Peak_Torque = forward_torque;
            }

            if (Cali_FSM.Status[status].Time < Cali.Startup_Blank_Ms || Get_ErrorCode() != ERROR_Enabled)
            {
                break;
            }

            if (forward_torque >= Cali.Locked_Torque && abs_omega <= Cali.Locked_Omega)
            {
                Cali.Locked_Cnt++;
                if (Cali.Locked_Cnt >= Cali.Confirm_Count)
                {
                    Cali.Locked_Cnt = 0;
                    Cali.Zero_Offset = Get_Now_Angle() - Joint_Max_Radian / Motor_To_Joint_Scale;
                    Cali_FSM.Set_Status(Joint_S2325_Cali_Status_RETURN_ZERO);
                    Reset_Planner();
                    Planner.Step(0.0f, static_cast<float>(period_ms) * 0.001f);
                    Control_Position(Planner.Get_Position(), Planner.Get_Velocity(), ff_torque, 0.0f, false);
                }
            }
            else
            {
                Cali.Locked_Cnt = (Cali.Locked_Cnt > Cali.Decay_Step) ? (Cali.Locked_Cnt - Cali.Decay_Step) : 0U;
            }
            break;
        }

        case Joint_S2325_Cali_Status_RETURN_ZERO:
        {
            Planner.Step(0.0f, static_cast<float>(period_ms) * 0.001f);
            Control_Position(Planner.Get_Position(), Planner.Get_Velocity(), ff_torque, 0.0f, false);

            if (Get_ErrorCode() == ERROR_Enabled &&
                fabsf(Get_Joint_Radian()) <= Cali.Return_Zero_Tolerance_Radian &&
                fabsf(Planner.Get_Position()) <= Cali.Return_Zero_Tolerance_Radian)
            {
                Cali_FSM.Set_Status(Joint_S2325_Cali_Status_DONE);
            }
            break;
        }

        case Joint_S2325_Cali_Status_DONE:
        {
            Planner.Step(0.0f, static_cast<float>(period_ms) * 0.001f);
            Control_Position(Planner.Get_Position(), Planner.Get_Velocity(), ff_torque, 0.0f, false);
            break;
        }

        case Joint_S2325_Cali_Status_IDLE:
        case Joint_S2325_Cali_Status_TIMEOUT:
        default:
        {
            Disable();
            break;
        }
    }
}

void Class_Joint_Gripper::Init(float roll_sign, float zero_offset_rad)
{
    Class_Gripper::Init();
    // 保持父类 Class_Gripper 内部差动随动方向不变，仅在对外关节边界做 URDF 符号与零偏对齐
    Roll_Sign = (roll_sign < 0.0f) ? -1.0f : 1.0f;
    Joint_Zero_Offset = zero_offset_rad;
}

void Class_Joint_Gripper::Set_Joint_Target_Radian(float target_joint_radian, float max_joint_omega)
{
    const float target_roll_radian = Normalize_Angle_Radian_PI_to_PI(target_joint_radian * Roll_Sign + Joint_Zero_Offset);
    Set_Target_Roll(target_roll_radian, max_joint_omega);
}

void Class_Joint_Gripper::Set_Joint_Target_Radian_Delta(float delta_joint_radian, float max_joint_omega)
{
    Set_Target_Roll_Delta(delta_joint_radian * Roll_Sign, max_joint_omega);
}

void Class_Joint_Gripper::Set_Joint_Target_Omega(float max_joint_omega)
{
    Set_Target_Roll_Omega(max_joint_omega);
}

void Class_Joint_Gripper::Disable()
{
    Set_Gripper_Control_Type(Gripper_Control_Type_DISABLE);
}

void Class_Joint_Gripper::Control_Position()
{
    Set_Gripper_Control_Type(Gripper_Control_Type_ENABLE);
}

void Class_Joint_Gripper::Control_Freedrive()
{
    Set_Gripper_Control_Type(Gripper_Control_Type_FREEDRIVE);
}

float Class_Joint_Gripper::Get_Joint_Target_Radian() const
{
    return Normalize_Angle_Radian_PI_to_PI(Roll_Sign * (Get_Target_Roll_Radian() - Joint_Zero_Offset));
}

float Class_Joint_Gripper::Get_Joint_Radian() const
{
    return Normalize_Angle_Radian_PI_to_PI(Roll_Sign * (Get_Now_Roll_Radian() - Joint_Zero_Offset));
}

float Class_Joint_Gripper::Get_Joint_Omega() const
{
    return Roll_Sign * Get_Now_Roll_Omega_Radian();
}

void Class_RoboticArm::Init()
{
    // 量程参数顺序：VMAX、TMAX、PMAX（FDCAN1 反馈 ID：0x11～0x16）；限位对应 M71_predev.urdf。
    J1_Yaw_4340.Init(&hfdcan1, DM_Motor_ID_0x01, DM_Motor_Control_Method_MIT_POSITION, 10.0f, 9.0f, 12.5f,
                     -0.78539f, 1.5708f, -1.0f / 2.0f);
    J1_Yaw_4340.Init_MIT(12.0f, 1.6f, 1.6f / 5.0f);
    J1_Yaw_4340.Init_Friction(2.39f, 0.84f, 0.05f);
    J1_Yaw_4340.Init_DOB(18.0f, 36.0f, 0.35f, 3.50f, 0.90f, true);
    J1_Yaw_4340.Init_Planner(1.5f, 4.0f, 45.0f, 8.0f);

    J2_Pitch_8009P.Init(&hfdcan1, DM_Motor_ID_0x02, DM_Motor_Control_Method_MIT_POSITION, 20.0f, 20.0f, 12.5f,
                        0.0f, 1.7279f, 1.0f);
    J2_Pitch_8009P.Init_MIT(30.0f, 4.5f, 4.5f / 4.0f);
    J2_Pitch_8009P.Init_Friction(0.37f, 0.0f, 0.05f);
    J2_Pitch_8009P.Init_DOB(10.0f, 20.0f, 1.25f, 1.80f, 0.85f, true);
    J2_Pitch_8009P.Init_Planner(1.5f, 4.0f, 45.0f, 8.0f);

    J3_Pitch_4340.Init(&hfdcan1, DM_Motor_ID_0x03, DM_Motor_Control_Method_MIT_POSITION, 20.0f, 25.0f, 12.5f,
                       -3.1416f, 0.0f, 1.0f);
    J3_Pitch_4340.Init_MIT(45.0f, 5.0f, 5.0f / 5.0f);
    J3_Pitch_4340.Init_Friction(0.75f, 0.0f, 0.05f);
    J3_Pitch_4340.Init_DOB(14.0f, 28.0f, 0.50f, 2.80f, 0.90f, true);
    J3_Pitch_4340.Init_Planner(1.5f, 5.0f, 70.0f, 8.0f);

    // J4 S2325 驱动器内置 GR 锁死为 19.2032，机械实际减速比为 25，用 Motor_To_Joint_Scale 补齐差值。
    J4_Roll_2325.Init(&hfdcan1, DM_Motor_ID_0x04, DM_Motor_Control_Method_MIT_POSITION, 20.0f, 10.0f, 12.5f,
                      -2.618f, 2.618f, 1.0f, Cali_J4_Timeout_Ms);
    J4_Roll_2325.Init_MIT(6.0f, 0.4f, 0.4f / 5.0f);
    J4_Roll_2325.Init_Friction(0.075f, 0.0f, 0.05f);
    J4_Roll_2325.Init_DOB(10.0f, 20.0f, 0.020f, 0.35f, 0.85f, true);
    J4_Roll_2325.Init_Planner(2.5f, 8.0f, 110.0f, 10.0f);

    J5_Pitch_2325.Init(&hfdcan1, DM_Motor_ID_0x05, DM_Motor_Control_Method_MIT_POSITION, 20.0f, 10.0f, 12.5f,
                       -1.5708f, 1.5708f, 1.0f, Cali_J5_Timeout_Ms);
    J5_Pitch_2325.Init_MIT(20.0f, 0.3f, 0.3f / 5.0f);
    J5_Pitch_2325.Init_Friction(0.16f, 0.0f, 0.05f);
    J5_Pitch_2325.Init_DOB(10.0f, 20.0f, 0.020f, 0.65f, 0.85f, true);
    J5_Pitch_2325.Init_Planner(2.5f, 8.0f, 110.0f, 10.0f);

    Gripper.Init(1.0f, 90.0f * DEG_TO_RAD);
    Kinematics.Init();
    Dynamics.Init(&RoboticArm_URDF_Model);
    Now_TCP_Pose = {};

    for (uint8_t joint = 0; joint < DM_Joint_Count; ++joint)
    {
        Target_Joint_Omega[joint] = DM_Joints[joint]->Planner.Get_V_Max();
    }
    Dynamics_Torque = {};
    Target_Joint_Omega[RoboticArm_Joint_J6] = Default_Gripper_Joint_Omega;
    Gripper.Set_Joint_Target_Omega(Default_Gripper_Joint_Omega);

    RoboticArm_Initialized = false;
    TCP_Payload_Enabled = false;
    Payload_Alpha = 0.0f;
    Cali_Prepare_J1_Radian = 0.0f;
    Calibration_FSM.Init(RoboticArm_Cali_Status_NUM, RoboticArm_Cali_Status_WAIT_START);
}

void Class_RoboticArm::Set_RoboticArm_Control_Type(Enum_RoboticArm_Control_Type __RoboticArm_Control_Type)
{
    RoboticArm_Control_Type = __RoboticArm_Control_Type;
}

void Class_RoboticArm::Set_TCP_Payload_Enabled(bool enabled)
{
    TCP_Payload_Enabled = enabled;
}

void Class_RoboticArm::Set_Gripper_Clamp_Command(Enum_Gripper_Clamp_Command __Gripper_Clamp_Command)
{
    Gripper.Set_Gripper_Clamp_Command(__Gripper_Clamp_Command);
}

void Class_RoboticArm::Set_Target_Joint_Radian(Enum_RoboticArm_Joint joint, float __Target_Radian)
{
    if (joint == RoboticArm_Joint_J6)
    {
        Gripper.Set_Joint_Target_Radian(__Target_Radian, Target_Joint_Omega[RoboticArm_Joint_J6]);
        return;
    }
    if (joint < DM_Joint_Count)
    {
        Math_Constrain(&__Target_Radian, DM_Joints[joint]->Get_Joint_Min_Radian(), DM_Joints[joint]->Get_Joint_Max_Radian());
        Target_Joint_Radian[joint] = __Target_Radian;
    }
}

void Class_RoboticArm::Set_Target_Joint_Radian_Delta(Enum_RoboticArm_Joint joint, float __Delta_Radian)
{
    if (joint == RoboticArm_Joint_J6)
    {
        Gripper.Set_Joint_Target_Radian_Delta(__Delta_Radian, Target_Joint_Omega[RoboticArm_Joint_J6]);
    }
    else if (joint < DM_Joint_Count)
    {
        Set_Target_Joint_Radian(joint, Target_Joint_Radian[joint] + __Delta_Radian);
    }
}

void Class_RoboticArm::Set_Target_Joint_Omega(Enum_RoboticArm_Joint joint, float __Target_Omega)
{
    if (joint < RoboticArm_Joint_NUM)
    {
        Target_Joint_Omega[joint] = __Target_Omega;
    }
    if (joint < DM_Joint_Count)
    {
        DM_Joints[joint]->Planner.Set_V_Max(__Target_Omega);
    }
    else if (joint == RoboticArm_Joint_J6)
    {
        Gripper.Set_Joint_Target_Omega(__Target_Omega);
    }
}

float Class_RoboticArm::Get_Target_Joint_Radian(Enum_RoboticArm_Joint joint) const
{
    if (joint == RoboticArm_Joint_J6)
    {
        return Gripper.Get_Joint_Target_Radian();
    }
    if (joint < DM_Joint_Count)
    {
        return Target_Joint_Radian[joint];
    }
    return 0.0f;
}

float Class_RoboticArm::Get_Now_Joint_Radian(Enum_RoboticArm_Joint joint) const
{
    if (joint < RoboticArm_Joint_NUM)
    {
        return Now_Joint_Radian[joint];
    }
    return 0.0f;
}

void Class_RoboticArm::Update_Feedback()
{
    J4_Roll_2325.Update_Disconnect_Check();
    J5_Pitch_2325.Update_Disconnect_Check();
    if (!J4_Roll_2325.Is_Calibrated() || !J5_Pitch_2325.Is_Calibrated())
    {
        RoboticArm_Initialized = false;
    }

    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        Now_Joint_Radian[j] = DM_Joints[j]->Get_Joint_Radian();
        Now_Joint_Omega[j] = DM_Joints[j]->Get_Joint_Omega();
    }
    Now_Joint_Radian[RoboticArm_Joint_J6] = Gripper.Get_Joint_Radian();
    Now_Joint_Omega[RoboticArm_Joint_J6] = Gripper.Get_Joint_Omega();

    // 每控制周期基于实时关节反馈刷新末端 TCP 位姿（当前仅用于观测）
    Kinematics.Fkine(Now_Joint_Radian, &Now_TCP_Pose);
}

void Class_RoboticArm::Update_Dynamics_Torque()
{
    const float alpha_step = Control_Period_S / Payload_Ramp_Time_S;
    if (TCP_Payload_Enabled)
    {
        Payload_Alpha += alpha_step;
    }
    else
    {
        Payload_Alpha -= alpha_step;
    }
    Math_Constrain(&Payload_Alpha, 0.0f, 1.0f);

    float q_rnea[RoboticArm_Joint_NUM] = {};
    float qd_rnea[RoboticArm_Joint_NUM] = {};
    float qdd_rnea[RoboticArm_Joint_NUM] = {};
    const bool use_planner_deriv =
        (RoboticArm_Control_Type == RoboticArm_Control_Type_POSITION) &&
        (Calibration_FSM.Get_Now_Status_Serial() == RoboticArm_Cali_Status_DONE);
    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        q_rnea[j] = Now_Joint_Radian[j];
        if (use_planner_deriv)
        {
            qd_rnea[j] = DM_Joints[j]->Planner.Get_Velocity();
            qdd_rnea[j] = DM_Joints[j]->Planner.Get_Acceleration();
        }
    }
    if (!J4_Roll_2325.Is_Calibrated())
    {
        q_rnea[RoboticArm_Joint_J4] = 0.0f;
        qd_rnea[RoboticArm_Joint_J4] = 0.0f;
        qdd_rnea[RoboticArm_Joint_J4] = 0.0f;
    }
    if (!J5_Pitch_2325.Is_Calibrated())
    {
        q_rnea[RoboticArm_Joint_J5] = 0.0f;
        qd_rnea[RoboticArm_Joint_J5] = 0.0f;
        qdd_rnea[RoboticArm_Joint_J5] = 0.0f;
    }
    q_rnea[RoboticArm_Joint_J6] = Now_Joint_Radian[RoboticArm_Joint_J6];

    const float *qd_ptr = use_planner_deriv ? qd_rnea : nullptr;
    const float *qdd_ptr = use_planner_deriv ? qdd_rnea : nullptr;

    if (Payload_Alpha <= 0.0f)
    {
        Dynamics.RNEA(q_rnea, qd_ptr, qdd_ptr, &Dynamics_Torque, Empty_Gripper_End_Joint_Idx);
    }
    else if (Payload_Alpha >= 1.0f)
    {
        Dynamics.RNEA(q_rnea, qd_ptr, qdd_ptr, &Dynamics_Torque, URDF_JOINT_END);
    }
    else
    {
        Struct_URDF_Dynamics_Result res_empty = {};
        Struct_URDF_Dynamics_Result res_full = {};
        if (Dynamics.RNEA(q_rnea, qd_ptr, qdd_ptr, &res_empty, Empty_Gripper_End_Joint_Idx) &&
            Dynamics.RNEA(q_rnea, qd_ptr, qdd_ptr, &res_full, URDF_JOINT_END))
        {
            Struct_URDF_Dynamics_Result blended = {};
            const uint8_t dof = Dynamics.Get_DOF();
            for (uint8_t j = 0U; j < dof; ++j)
            {
                blended.gravity[j] = res_empty.gravity[j] + Payload_Alpha * (res_full.gravity[j] - res_empty.gravity[j]);
                blended.coriolis[j] = res_empty.coriolis[j] + Payload_Alpha * (res_full.coriolis[j] - res_empty.coriolis[j]);
                blended.inertial[j] = res_empty.inertial[j] + Payload_Alpha * (res_full.inertial[j] - res_empty.inertial[j]);
                blended.total[j] = blended.gravity[j] + blended.coriolis[j] + blended.inertial[j];
            }
            Dynamics_Torque = blended;
        }
    }
}

void Class_RoboticArm::Disable_Controlled_Joints()
{
    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        DM_Joints[j]->Disable();
        DM_Joints[j]->Reset_Planner();
    }
}

void Class_RoboticArm::Hold_Cali_Prepare_Pose()
{
    const float prepare_radian[3] = {Cali_Prepare_J1_Radian, Cali_Prepare_J2_Radian, Cali_Prepare_J3_Radian};
    for (uint8_t j = 0; j < 3U; ++j)
    {
        Class_Joint_DM_Motor *joint = DM_Joints[j];
        joint->Planner.Set_V_Max(Cali_Prepare_Omega);
        joint->Planner.Step(prepare_radian[j], Control_Period_S);
        joint->Control_Position(joint->Planner.Get_Position(), joint->Planner.Get_Velocity(),
                                Dynamics_Torque.gravity[j], 0.0f, false);
    }
}

void Class_RoboticArm::Update_Calibration_FSM()
{
    const uint8_t status = Calibration_FSM.Get_Now_Status_Serial();
    Calibration_FSM.Status[status].Time += Control_Period_Ms;

    switch (static_cast<Enum_RoboticArm_Cali_Status>(status))
    {
        case RoboticArm_Cali_Status_WAIT_START:
        {
            bool all_online = true;
            for (uint8_t j = 0; j < DM_Joint_Count; ++j)
            {
                if (DM_Joints[j]->Get_DM_Motor_Status() != DM_Motor_Status_ENABLE)
                {
                    all_online = false;
                    break;
                }
            }
            if (!all_online)
            {
                Disable_Controlled_Joints();
                break;
            }

            Cali_Prepare_J1_Radian = Now_Joint_Radian[RoboticArm_Joint_J1];
            for (uint8_t j = 0; j < 3U; ++j)
            {
                DM_Joints[j]->Reset_Planner();
                DM_Joints[j]->Planner.Set_V_Max(Cali_Prepare_Omega);
            }
            Calibration_FSM.Set_Status(RoboticArm_Cali_Status_PREPARE_J2_J3);
            break;
        }

        // 准备状态：将J2-Pitch J3-Pitch各自抬起30°，为J4/J5的校准预留空间
        case RoboticArm_Cali_Status_PREPARE_J2_J3:
        {
            // 前置移位期间：J4/J5 保持失能；J1 锁当前角，J2/J3 以 0.5 rad/s 移动到 ±30°。
            Hold_Cali_Prepare_Pose();
            J4_Roll_2325.Disable();
            J5_Pitch_2325.Disable();

            const bool j2_ready = (J2_Pitch_8009P.Get_ErrorCode() == ERROR_Enabled) &&
                                  (fabsf(Now_Joint_Radian[RoboticArm_Joint_J2] - Cali_Prepare_J2_Radian) <= Cali_Prepare_Tolerance_Radian);
            const bool j3_ready = (J3_Pitch_4340.Get_ErrorCode() == ERROR_Enabled) &&
                                  (fabsf(Now_Joint_Radian[RoboticArm_Joint_J3] - Cali_Prepare_J3_Radian) <= Cali_Prepare_Tolerance_Radian);
            if (j2_ready && j3_ready)
            {
                J4_Roll_2325.Start_Calibration();
                J5_Pitch_2325.Start_Calibration();
                Calibration_FSM.Set_Status(RoboticArm_Cali_Status_CALIBRATING);
            }
            break;
        }

        // 校准进行阶段，此阶段调用J4/J5独立的校准状态机进行校准，互不干扰
        case RoboticArm_Cali_Status_CALIBRATING:
        {
            Hold_Cali_Prepare_Pose();

            J4_Roll_2325.Step_Calibration(Control_Period_Ms, Dynamics_Torque.gravity[RoboticArm_Joint_J4]);
            J5_Pitch_2325.Step_Calibration(Control_Period_Ms, Dynamics_Torque.gravity[RoboticArm_Joint_J5]);

            const Enum_Joint_S2325_Cali_Status j4_status = J4_Roll_2325.Get_Calibration_Status();
            const Enum_Joint_S2325_Cali_Status j5_status = J5_Pitch_2325.Get_Calibration_Status();
            if (j4_status == Joint_S2325_Cali_Status_TIMEOUT ||
                j5_status == Joint_S2325_Cali_Status_TIMEOUT ||
                j4_status == Joint_S2325_Cali_Status_IDLE ||
                j5_status == Joint_S2325_Cali_Status_IDLE)
            {
                // 任一轴超时或掉线即视为校准失败：全臂失能，禁止进入正常控制。
                Disable_Controlled_Joints();
                Calibration_FSM.Set_Status(RoboticArm_Cali_Status_FAILED);
                break;
            }

            if (J4_Roll_2325.Is_Calibrated() && J5_Pitch_2325.Is_Calibrated())
            {
                // 跳转 POSITION 控制模式：恢复各轴正常速度上限；前三轴保持当前角，后两轴保持校准后的 0.0f。
                for (uint8_t j = 0; j < DM_Joint_Count; ++j)
                {
                    DM_Joints[j]->Planner.Set_V_Max(Target_Joint_Omega[j]);
                }
                Target_Joint_Radian[RoboticArm_Joint_J1] = Now_Joint_Radian[RoboticArm_Joint_J1];
                Target_Joint_Radian[RoboticArm_Joint_J2] = Now_Joint_Radian[RoboticArm_Joint_J2];
                Target_Joint_Radian[RoboticArm_Joint_J3] = Now_Joint_Radian[RoboticArm_Joint_J3];
                Target_Joint_Radian[RoboticArm_Joint_J4] = 0.0f;
                Target_Joint_Radian[RoboticArm_Joint_J5] = 0.0f;
                RoboticArm_Initialized = true;
                Calibration_FSM.Set_Status(RoboticArm_Cali_Status_DONE);
            }
            break;
        }

        // 失败状态，全臂失能
        case RoboticArm_Cali_Status_FAILED:
        {
            Disable_Controlled_Joints();
            break;
        }

        case RoboticArm_Cali_Status_DONE:
        default:
            break;
    }
}

// 位置控制模式，各关节先同步步进轨迹规划器，再以当拍 (qd, qdd) 更新完整逆动力学前馈后下发 MIT 控制
void Class_RoboticArm::Control_Position()
{
    bool active[DM_Joint_Count] = {};
    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        if ((j == RoboticArm_Joint_J4 && !J4_Roll_2325.Is_Calibrated()) ||
            (j == RoboticArm_Joint_J5 && !J5_Pitch_2325.Is_Calibrated()))
        {
            DM_Joints[j]->Disable();
            continue;
        }

        Class_Joint_DM_Motor *joint = DM_Joints[j];
        if (joint->Get_DM_Motor_Control_Status() == DM_Motor_Control_Status_DISABLE)
        {
            Target_Joint_Radian[j] = Now_Joint_Radian[j];
            joint->Reset_Planner();
        }
        joint->Planner.Step(Target_Joint_Radian[j], Control_Period_S);
        active[j] = true;
    }

    Update_Dynamics_Torque();

    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        if (active[j])
        {
            Class_Joint_DM_Motor *joint = DM_Joints[j];
            joint->Control_Position(joint->Planner.Get_Position(), joint->Planner.Get_Velocity(),
                                    Dynamics_Torque.gravity[j],
                                    Dynamics_Torque.coriolis[j] + Dynamics_Torque.inertial[j]);
        }
    }
    Gripper.Control_Position();
}

// 自由拖动模式，关断位置刚度并通过轻量阻尼与 RNEA 重力前馈维持悬停
void Class_RoboticArm::Control_Freedrive()
{
    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        if ((j == RoboticArm_Joint_J4 && !J4_Roll_2325.Is_Calibrated()) ||
            (j == RoboticArm_Joint_J5 && !J5_Pitch_2325.Is_Calibrated()))
        {
            DM_Joints[j]->Disable();
            continue;
        }

        // 实时锁存当前关节角，保证切回 POSITION 模式时无扰接管
        Target_Joint_Radian[j] = Now_Joint_Radian[j];
        DM_Joints[j]->Control_Freedrive(Dynamics_Torque.gravity[j]);
    }
    Gripper.Control_Freedrive();
}

void Class_RoboticArm::Output()
{
    for (uint8_t j = 0; j < DM_Joint_Count; ++j)
    {
        DM_Joints[j]->TIM_Process_PeriodElapsedCallback();
    }
    Gripper.TIM_Calculate_PeriodElapsedCallback();
}

void Class_RoboticArm::TIM_Calculate_PeriodElapsedCallback()
{
    // 更新各个关节的状态（角度、校准状态、正运动学）
    Update_Feedback();

    // 根据臂的工作模式对关节电机进行对应的控制和输出

    // 使能态（位置控制 / 自由拖动）：均先完成整臂校准，再按对应模式输出控制指令
    if (RoboticArm_Control_Type == RoboticArm_Control_Type_POSITION ||
        RoboticArm_Control_Type == RoboticArm_Control_Type_FREEDRIVE)
    {
        // 检测校准状态，若未完成则继续执行校准 FSM；若已完成则进入当前目标控制律
        if (Calibration_FSM.Get_Now_Status_Serial() != RoboticArm_Cali_Status_DONE)
        {
            Update_Dynamics_Torque();
            Gripper.Control_Position();
            Update_Calibration_FSM();
        }
        else if (RoboticArm_Control_Type == RoboticArm_Control_Type_POSITION)
        {
            // Control_Position 内部先同步 Planner.Step 再调 Update_Dynamics_Torque，消除 1 拍相位差
            Control_Position();
        }
        else
        {
            Update_Dynamics_Torque();
            Control_Freedrive();
        }
    }
    // 失能模式
    else
    {
        Update_Dynamics_Torque();
        Disable_Controlled_Joints();
        Gripper.Disable();
        // 校准未完成时切回 DISABLE，不保留校准未完成状态，下次重新校准；已完成校准的则保留状态。
        if (Calibration_FSM.Get_Now_Status_Serial() != RoboticArm_Cali_Status_DONE &&
            Calibration_FSM.Get_Now_Status_Serial() != RoboticArm_Cali_Status_WAIT_START)
        {
            J4_Roll_2325.Reset_Calibration();
            J5_Pitch_2325.Reset_Calibration();
            Calibration_FSM.Set_Status(RoboticArm_Cali_Status_WAIT_START);
        }
    }

    // 输出到各个关节的控制指令上
    Output();
}
/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
