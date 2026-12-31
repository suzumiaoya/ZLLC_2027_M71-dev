/**
 * @file crt_gripper.h
 * @author hsl by suzumiaoya
 * @brief 旋转夹爪机构类, 对外提供 Roll 角度及 OPEN/CLOSE 张合控制
 * @version V1.2
 * @date 2026-12-19
 *
 * @copyright ZLLC 2027
 *
 */

#ifndef CRT_GRIPPER_H
#define CRT_GRIPPER_H

/* Includes ------------------------------------------------------------------*/

#include "alg_dob.h"
#include "alg_fsm.h"
#include "alg_traj_planner.h"
#include "dvc_djimotor.h"
#include "dvc_dmmotor.h"
#include <math.h>

/* Exported macros -----------------------------------------------------------*/

// 按 3A 约对应 1Nm 估算（经 OpenOCD 实测等效约 2986 CAN/Nm）：扭矩(Nm)乘此系数得到 CAN 电流映射值，不是安培值
#define M2006_TORQUE_TO_CURRENT (3000.0f)

/* Exported types ------------------------------------------------------------*/

// 夹爪机械属性结构体（编译期修改机械参数时集中管理）
struct Struct_Gripper_Mechanics_Const
{
    float Gear_Ratio_DM2ROLL = (17.0f / 34.0f);
    float Direction_DM2ROLL = -1.0f;
    float Direction_DJI2CLAMP = 1.0f;
};

// 夹爪张合轴可调参数（夹持坐标系下：负向为张开，正向为闭合；时间单位 ms，电流为 CAN 映射值）
struct Struct_Gripper_Clamp_Param
{
    float Omega_Kp = 1200.0f;
    float Output_Max = 9000.0f;
    float Spring_Current = -1000.0f;
    float Target_Clamp_Current = 2000.0f;    // 基础夹持电流（不含随动速度环输出）
    float Close_Soft_Omega = 3.0f;           // CLAMP 弹簧自由闭合时衰减电机主动出力的速度门限，rad/s
    uint16_t Clamp_Ramp_Time_Ms = 30U;       // 进入 CLAMP 后的基础夹持力斜坡时长，ms

    float Open_Omega = -5.0f;
    float Opening_Current_Max = 4000.0f;     // OPENING 阶段张开方向最大电流幅值
    float Open_Stall_Omega = 0.30f;          // 张开触限位判定的最大相对速度，rad/s
    float Open_Stall_Current = 3300.0f;      // 张开触限位判定的最小反向电流幅值
    uint16_t Ignore_Time_Ms = 50U;           // 进入 OPENING 后的初始消隐时间，ms
    uint16_t Confirm_Time_Ms = 20U;          // 张开触限位连续确认时间，ms
    uint16_t Open_Timeout_Ms = 2000U;        // OPENING 超时兜底时间（原地锚定进 OPENED，不死锁），ms

    float Open_Hold_Kp = 15000.0f;           // OPENED 相对位置 φ_c 保持刚度（CAN 映射值 / rad）
    float Open_Hold_Current_Max = 3200.0f;   // OPENED 位置保持基础电流反向幅值上限
};

// 旋转轴 MIT 阻抗、解耦前馈、堵转让步、温度阈值与运行态观测数据
struct Struct_Gripper_MIT_Param
{
    // Roll 输出轴侧业务参数（Nm/rad、Nm）
    float Roll_Kp = 6.0f;
    float Roll_Hold_Kp = 18.0f;              // OPENING 壳体锁止刚度（Nm/rad）
    float Roll_Max_Torque = 2.0f;
    float Roll_Hold_Max_Torque = 3.0f;
    float Clamp_Decouple_Gain = 1.10f;
    // Roll 轴参考速度平滑摩擦前馈（输出轴侧 Nm、Nm·s/rad、rad/s，取实测 0.30 Nm 的 75%）
    bool Roll_Friction_Enable = true;
    float Roll_Coulomb_Torque = 0.22f;
    float Roll_Viscous_Coeff = 0.0f;
    float Roll_Friction_Smooth_Omega = 0.05f;
    // 增量旋转时夹爪 Roll 目标相对当前角的最大超前量（取 PI * 0.8 在 ±π 优弧边界前留 20% 余量，防优弧反转）
    float Roll_Max_Lead_Radian = PI * 0.8f;

    // DM3507 电机轴侧底层阻尼（Nm·s/rad）、绕组热安全硬限幅（Nm）与过温迟滞阈值（℃）
    float DM_Kd = 0.12f;
    float DM_Hold_Kd = 0.22f;                // OPENING 阶段 DM3507 内环阻尼（Nm·s/rad）
    float DM_Kd_Freedrive = 0.03f;
    float DM_Torque_Safe_Max = 1.8f;
    float DM_Over_Temp_On_Celsius = 75.0f;
    float DM_Over_Temp_Off_Celsius = 60.0f;

    // 持续堵转自动锁存当前角泄力参数（仅在 CLAMP/OPENED 定位态生效）
    bool Stall_Yield_Enable = true;
    float Stall_Angle_Error_Rad = 0.15f;     // 常温由力矩门槛主导（~16.2°），过温 >=75℃ 时可使 8.6° 以上中等力矩卡死提前泄力
    float Stall_Omega_Rad = 0.15f;
    float Stall_Torque_Ratio = 0.85f;
    uint16_t Stall_Confirm_Time_Ms = 800U;
    uint16_t Stall_Decay_Step_Ms = 4U;

    // 运行态调试观测字段
    uint16_t Stall_Timer_Ms = 0U;
    bool Stall_Yield_Triggered = false;
    float Now_Roll_Ctrl_Torque = 0.0f;
    float Now_Roll_Friction_Torque = 0.0f;
    float Now_Clamp_Decouple_Torque = 0.0f;
    float Now_DM_Cmd_Torque = 0.0f;
};

// 夹爪特化达妙电机子类（多圈解卷 + 50ms 周期 0xFB 清错 + 仅打包控制帧）
class Class_Gripper_DM_Motor : public Class_DM_Motor
{
public:
    void Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
              float __Omega_Max = 50.0f, float __Torque_Max = 5.0f, float __Angle_Max = 3.1415f);

    void TIM_Alive_PeriodElapsedCallback() override;
    void TIM_Process_PeriodElapsedCallback() override;
    void Reset_Multi_Turn_Radian();

    inline float Get_Now_Multi_Turn_Radian() const;
    inline bool Get_Radian_Initialized() const;

protected:
    void Data_Process(uint8_t *Rx_Data) override;

private:
    volatile bool Radian_Initialized = false;
    float Pre_Feedback_Radian = 0.0f;
    volatile float Now_Multi_Turn_Radian = 0.0f;
};

// 夹爪控制状态枚举
enum Enum_Gripper_Control_Type : uint8_t
{
    Gripper_Control_Type_DISABLE = 0,
    Gripper_Control_Type_ENABLE,
    // 自由拖动模式：关断 Roll 刚度、保留阻尼与 M2006 解耦前馈，切回 ENABLE 无扰接管
    Gripper_Control_Type_FREEDRIVE,
    // DM3507 上报故障码触发的自锁失能态：禁止常规 ENABLE/FREEDRIVE 覆盖，需通过 Try_Recover_From_Error() 或切 DISABLE 退出
    Gripper_Control_Type_ERROR,
};

// 夹爪张合指令枚举
enum Enum_Gripper_Clamp_Command : uint8_t
{
    Gripper_Clamp_Command_OPEN = 0,
    Gripper_Clamp_Command_CLOSE,
};

// 夹爪张合状态机枚举（配合 Class_FSM 使用）
enum Enum_Gripper_Clamp_Status : uint8_t
{
    Gripper_Clamp_Status_DISABLED = 0,
    Gripper_Clamp_Status_CLAMP,
    Gripper_Clamp_Status_OPENING,
    Gripper_Clamp_Status_OPENED,
    Gripper_Clamp_Status_NUM,
};

// 夹爪运动学反馈数据结构体
struct Struct_Gripper_Data
{
    float Now_Roll_Radian;
    float Now_Roll_Omega_Radian;
    // M2006 与 DM 运动解耦后的相对张合角及相对角速度
    float Now_Clamp_Radian;
    float Now_Clamp_Omega_Radian;
};

/**
 * @brief Specialized, 旋转夹爪机构类
 *
 */
class Class_Gripper
{
public:
    // 成员电机、张合状态机、规划器、扰动观测器、可调参数与运动学反馈（公开便于 CAN 分发、错峰调度及 Watch/Ozone 调试）
    Class_Gripper_DM_Motor DM_Motor_Rotary;
    Class_DJI_Motor_C610 DJI_Motor_Clamp;
    Class_FSM Clamp_FSM;
    Class_Pos_Planner Roll_Planner;
    Class_Momentum_DOB Roll_DOB;
    Struct_Gripper_Clamp_Param Clamp_Param;
    Struct_Gripper_MIT_Param Roll_MIT;
    Struct_Gripper_Data Gripper_Data = {};

    void Init();

    // Roll 轴目标角度与最大角速度，单位分别为 rad、rad/s
    void Set_Target_Roll(float __Target_Roll_Radian, float __Target_Roll_Omega_Radian = 5.0f);
    // Roll 轴增量目标与最大角速度（仅在 CLAMP/OPENED 状态生效，内部限幅在 ±Roll_Max_Lead_Radian 内防优弧反转）
    void Set_Target_Roll_Delta(float __Delta_Roll_Radian, float __Target_Roll_Omega_Radian = 5.0f);
    inline void Set_Target_Roll_Omega(float __Target_Roll_Omega_Radian);
    inline float Get_Target_Roll_Radian() const;
    inline float Get_Now_Roll_Radian() const;
    inline float Get_Now_Roll_Omega_Radian() const;

    inline void Set_Gripper_Clamp_Command(Enum_Gripper_Clamp_Command __Gripper_Clamp_Command);
    // 处于 ERROR 时忽略常规 ENABLE/FREEDRIVE，需通过 Try_Recover_From_Error() 或整臂 DISABLE 退出
    void Set_Gripper_Control_Type(Enum_Gripper_Control_Type __Gripper_Control_Type);
    // 故障自锁恢复接口：仅当 DM3507 在线且错误码已清为 0/1 时退回 DISABLE，交由上层无扰重使能
    bool Try_Recover_From_Error();
    inline Enum_Gripper_Control_Type Get_Gripper_Control_Type() const;
    inline Enum_Gripper_Clamp_Status Get_Gripper_Clamp_Status();
    // DM3507 线圈过温报警查询（用于蜂鸣器提示，并参与堵转让步或条件判定，不与 Gripper_Control_Type_ERROR 混用）
    inline bool Is_Over_Temp() const;

    // 2ms 控制周期主解算回调：运动学 -> 安全与状态转移 -> 张合/Roll 输出打包
    void TIM_Calculate_PeriodElapsedCallback();

private:
    Struct_Gripper_Mechanics_Const Mechanics_Const;

    // 夹爪自身控制状态与最近一次触发 ERROR 的 DM3507 故障码
    Enum_Gripper_Control_Type Gripper_Control_Type = Gripper_Control_Type_DISABLE;
    Enum_DM_Motor_ErrorCode Last_DM_Error_Code = ERROR_Disabled;
    bool DM_Over_Temp_Alarm = false;

    // Roll 控制变量
    float Target_Roll_Radian = 0.0f;
    float Target_Roll_Omega_Radian = 5.0f;

    // 张合状态机相关变量
    Enum_Gripper_Clamp_Command Gripper_Clamp_Command = Gripper_Clamp_Command_CLOSE;
    float Clamp_Hold_Roll_Total_Radian = 0.0f;
    float Open_Anchor_Clamp_Radian = 0.0f;
    float Roll_Follow_Omega_LPF = 0.0f;
    float Open_Decouple_Current_LPF = -1000.0f;
    uint16_t Contact_Confirm_Time_Ms = 0U;

    // 旋转齿轮的连续角度及角速度（已包含 DM 到齿轮的传动比和方向）
    float Now_Roll_Total_Radian = 0.0f;
    float Now_Roll_Gear_Omega_Radian = 0.0f;

    void Calculate_Kinematics();
    void Update_Clamp_Transition(uint32_t period_ms);
    void Restore_Roll_After_Opening();
    void Reset_Roll_Motion_State();
    void Disable_Motors_Output();
    float Compute_Clamp_Output(Enum_Gripper_Clamp_Status clamp_status, uint32_t status_time_ms);
    void Compute_Roll_MIT_Output(Enum_Gripper_Clamp_Status clamp_status, float clamp_base_current);
    void Update_Roll_Stall_Yield(float roll_error_rad, float roll_ctrl_torque,
                                 float active_roll_max_torque, uint32_t period_ms);
};

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

inline float Class_Gripper_DM_Motor::Get_Now_Multi_Turn_Radian() const
{
    return Now_Multi_Turn_Radian;
}

inline bool Class_Gripper_DM_Motor::Get_Radian_Initialized() const
{
    return Radian_Initialized;
}

inline void Class_Gripper::Set_Target_Roll_Omega(float __Target_Roll_Omega_Radian)
{
    Target_Roll_Omega_Radian = fabsf(__Target_Roll_Omega_Radian);
    Roll_Planner.Set_V_Max(Target_Roll_Omega_Radian);
}

inline float Class_Gripper::Get_Target_Roll_Radian() const
{
    return Target_Roll_Radian;
}

inline float Class_Gripper::Get_Now_Roll_Radian() const
{
    return Gripper_Data.Now_Roll_Radian;
}

inline float Class_Gripper::Get_Now_Roll_Omega_Radian() const
{
    return Gripper_Data.Now_Roll_Omega_Radian;
}

inline void Class_Gripper::Set_Gripper_Clamp_Command(Enum_Gripper_Clamp_Command __Gripper_Clamp_Command)
{
    Gripper_Clamp_Command = __Gripper_Clamp_Command;
}

inline Enum_Gripper_Control_Type Class_Gripper::Get_Gripper_Control_Type() const
{
    return Gripper_Control_Type;
}

inline Enum_Gripper_Clamp_Status Class_Gripper::Get_Gripper_Clamp_Status()
{
    return static_cast<Enum_Gripper_Clamp_Status>(Clamp_FSM.Get_Now_Status_Serial());
}

inline bool Class_Gripper::Is_Over_Temp() const
{
    return DM_Over_Temp_Alarm;
}

#endif
