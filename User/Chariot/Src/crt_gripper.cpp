/**
 * @file crt_gripper.cpp
 * @author hsl by suzumiaoya
 * @brief 旋转夹爪机构类实现
 * @version V1.2
 * @date 2026-12-19
 *
 * @copyright ZLLC 2027
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_gripper.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

// 直接复用 dvc_dmmotor.cpp 中的 0xFB 清错帧，不改动全队共用驱动层
extern uint8_t DM_Motor_CAN_Message_Clear_Error[8];

static constexpr uint32_t Gripper_Control_Period_Ms = 2U;        // 交互层每 2ms 调用一次
static constexpr float Gripper_Control_Period_S = 0.002f;        // 离散控制周期，s
static constexpr float Roll_Follow_LPF_Alpha = 0.20f;            // M2006 随动 Roll 角速度一阶低通系数（2ms 周期，约 20Hz 截止）
static constexpr float Open_Decouple_LPF_Alpha = 0.10f;          // OPENED 位置保持电流前馈一阶低通系数（2ms 周期）

// Roll 轴三阶 S 曲线规划器初始化参数（仅 Init 生效）
static constexpr float Roll_Planner_A_Max = 20.0f;
static constexpr float Roll_Planner_J_Max = 250.0f;
static constexpr float Roll_Planner_Kp_Pos = 10.0f;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

void Class_Gripper_DM_Motor::Init(FDCAN_HandleTypeDef *hcan, Enum_DM_Motor_ID __CAN_ID, Enum_DM_Motor_Control_Method __Control_Method,
                                  float __Omega_Max, float __Torque_Max, float __Angle_Max)
{
    Class_DM_Motor::Init(hcan, __CAN_ID, __Control_Method, __Omega_Max, __Torque_Max, __Angle_Max);
    Reset_Multi_Turn_Radian();
}

void Class_Gripper_DM_Motor::Data_Process(uint8_t *Rx_Data)
{
    Class_DM_Motor::Data_Process(Rx_Data);

    const float feedback_radian = Data.Now_Angle;
    if (!Radian_Initialized)
    {
        // 首帧可能已包含电机内部记录的角度，直接作为多圈初值
        Pre_Feedback_Radian = feedback_radian;
        Now_Multi_Turn_Radian = feedback_radian;
        Radian_Initialized = true;
    }
    else
    {
        float delta_radian = feedback_radian - Pre_Feedback_Radian;
        // 相邻反馈的实际转角应小于 Angle_Max；跨越 [-Angle_Max, +Angle_Max] 边界时按 2*Angle_Max 解卷
        if (delta_radian > Angle_Max)
        {
            delta_radian -= 2.0f * Angle_Max;
        }
        else if (delta_radian < -Angle_Max)
        {
            delta_radian += 2.0f * Angle_Max;
        }
        Now_Multi_Turn_Radian += delta_radian;
        Pre_Feedback_Radian = feedback_radian;
    }
}

void Class_Gripper_DM_Motor::TIM_Alive_PeriodElapsedCallback()
{
    const uint32_t current_flag = Flag;
    const bool online = (current_flag != Pre_Flag);
    // 电机在线但存在故障码（既非失能态 0 也非使能态 1）时，在 50ms 存活周期内优先发送 0xFB 清错帧；
    // 仍同步刷新在线标志，防止清错期间被基类误判掉线而跳过正常保活计数
    if (online &&
        (Data.ErrorCode != ERROR_Disabled) &&
        (Data.ErrorCode != ERROR_Enabled))
    {
        DM_Motor_Status = DM_Motor_Status_ENABLE;
        Pre_Flag = current_flag;

        // 按达妙当前控制模式拼接发送帧 ID（MIT 模式直接用 CAN_ID 0x06，位置速度模式加 0x100，速度模式加 0x200）
        uint16_t tx_id = CAN_ID;
        switch (DM_Motor_Control_Method)
        {
            case DM_Motor_Control_Method_MIT_POSITION:
            case DM_Motor_Control_Method_MIT_OMEGA:
            case DM_Motor_Control_Method_MIT_ANGLE:
            case DM_Motor_Control_Method_MIT_IMU_Angle:
            case DM_Motor_Control_Method_MIT_OPENLOOP:
                break;
            case DM_Motor_Control_Method_POSITION_OMEGA:
                tx_id += 0x100;
                break;
            case DM_Motor_Control_Method_OMEGA:
                tx_id += 0x200;
                break;
            default:
                return;
        }
        // 故障未清除前持续发送 0xFB 清错帧；按 DM-J3507 手册，清除成功后电机回到失能态 (ERR = 0) 而非自动使能
        // 待故障码清为 0/1 后，下一周期不再进入本分支，恢复走基类常规在线保活/控制流程
        CAN_Send_Data(CAN_Manage_Object->CAN_Handler, tx_id, DM_Motor_CAN_Message_Clear_Error, 8);
        return;
    }

    Class_DM_Motor::TIM_Alive_PeriodElapsedCallback();
    if (Get_DM_Motor_Status() != DM_Motor_Status_ENABLE)
    {
        // DM3507 自身掉线视为可能重启：清零多圈初始化标志，避免重连后按旧圈数跳变
        Reset_Multi_Turn_Radian();
    }
}

void Class_Gripper_DM_Motor::TIM_Process_PeriodElapsedCallback()
{
    Pack_Control_Frame(Target_Angle, Target_Omega, Target_Torque, MIT_K_P, MIT_K_D);
}

void Class_Gripper_DM_Motor::Reset_Multi_Turn_Radian()
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Radian_Initialized = false;
    Pre_Feedback_Radian = 0.0f;
    Now_Multi_Turn_Radian = 0.0f;
    __set_PRIMASK(primask);
}

void Class_Gripper::Init()
{
    // DM3507 切为 MIT 控制模式（发送 0x06，反馈 0x16，推荐上位机 CTRL_MODE=MIT, VMAX=20, TMAX=5, PMAX=3.1415）
    DM_Motor_Rotary.Init(&hfdcan1, DM_Motor_ID_0x06, DM_Motor_Control_Method_MIT_OMEGA, 20.0f, 5.0f, 3.1415f);
    // M2006 与所有关节共线于 FDCAN1（发送 0x1FF 槽位 3，反馈 0x207，减速比 36），使用原生 C610 驱动直接写电流缓存
    DJI_Motor_Clamp.Init(&hfdcan1, DJI_Motor_ID_0x207, DJI_Motor_Control_Method_TORQUE, 36.0f, 10000.0f);
    DJI_Motor_Clamp.Set_Out(0.0f);

    Clamp_Param = Struct_Gripper_Clamp_Param{};
    Roll_MIT = Struct_Gripper_MIT_Param{};
    Roll_Planner.Init(Target_Roll_Omega_Radian, Roll_Planner_A_Max, Roll_Planner_J_Max,
                      Roll_Planner_Kp_Pos, -PI, PI, false);
    Roll_DOB.Init(12.0f, 24.0f, 0.008f, 0.55f, 0.90f, true);

    Target_Roll_Radian = 0.0f;
    Clamp_Hold_Roll_Total_Radian = 0.0f;
    Open_Anchor_Clamp_Radian = 0.0f;
    Roll_Follow_Omega_LPF = 0.0f;
    Open_Decouple_Current_LPF = Clamp_Param.Spring_Current;
    Contact_Confirm_Time_Ms = 0U;
    Gripper_Control_Type = Gripper_Control_Type_DISABLE;
    Last_DM_Error_Code = ERROR_Disabled;
    DM_Over_Temp_Alarm = false;
    Clamp_FSM.Init(Gripper_Clamp_Status_NUM, Gripper_Clamp_Status_DISABLED);
}

void Class_Gripper::Set_Gripper_Control_Type(Enum_Gripper_Control_Type __Gripper_Control_Type)
{
    if (__Gripper_Control_Type == Gripper_Control_Type_DISABLE)
    {
        // 整臂失能时允许从任意状态（含 ERROR）退出
        Gripper_Control_Type = Gripper_Control_Type_DISABLE;
    }
    else if (((__Gripper_Control_Type == Gripper_Control_Type_ENABLE) ||
              (__Gripper_Control_Type == Gripper_Control_Type_FREEDRIVE)) &&
             (Gripper_Control_Type != Gripper_Control_Type_ERROR))
    {
        // 处于 ERROR 自锁时忽略上层周期性 ENABLE/FREEDRIVE 请求，避免未恢复即重新上电
        Gripper_Control_Type = __Gripper_Control_Type;
    }
    else if (__Gripper_Control_Type == Gripper_Control_Type_ERROR)
    {
        Gripper_Control_Type = Gripper_Control_Type_ERROR;
    }
}

bool Class_Gripper::Try_Recover_From_Error()
{
    // 由交互层模式切换（SWC 跳变沿）调用；仅当电机在线且清错完成后退回 DISABLE，
    // 再由下一 2ms 周期切回 ENABLE
    if (Gripper_Control_Type != Gripper_Control_Type_ERROR)
    {
        return false;
    }
    const Enum_DM_Motor_ErrorCode dm_err = DM_Motor_Rotary.Get_ErrorCode();
    if ((DM_Motor_Rotary.Get_DM_Motor_Status() != DM_Motor_Status_ENABLE) ||
        ((dm_err != ERROR_Disabled) && (dm_err != ERROR_Enabled)))
    {
        // 若故障尚未消除（如仍处于过温保护阈值内），保持 ERROR 等候下次切换重试
        return false;
    }
    Gripper_Control_Type = Gripper_Control_Type_DISABLE;
    return true;
}

void Class_Gripper::Set_Target_Roll(float __Target_Roll_Radian, float __Target_Roll_Omega_Radian)
{
    Target_Roll_Omega_Radian = fabsf(__Target_Roll_Omega_Radian);
    const Enum_Gripper_Clamp_Status status = Get_Gripper_Clamp_Status();
    if ((status == Gripper_Clamp_Status_CLAMP) ||
        (status == Gripper_Clamp_Status_OPENED))
    {
        const float normalized_target = Normalize_Angle_Radian_PI_to_PI(__Target_Roll_Radian);
        if (fabsf(Normalize_Angle_Radian_PI_to_PI(normalized_target - Target_Roll_Radian)) > 1e-4f)
        {
            Roll_MIT.Stall_Yield_Triggered = false;
            Roll_MIT.Stall_Timer_Ms = 0U;
        }
        Target_Roll_Radian = normalized_target;
    }
}

void Class_Gripper::Set_Target_Roll_Delta(float __Delta_Roll_Radian, float __Target_Roll_Omega_Radian)
{
    Target_Roll_Omega_Radian = fabsf(__Target_Roll_Omega_Radian);
    const Enum_Gripper_Clamp_Status status = Get_Gripper_Clamp_Status();
    if ((status == Gripper_Clamp_Status_CLAMP) ||
        (status == Gripper_Clamp_Status_OPENED))
    {
        if (__Delta_Roll_Radian != 0.0f)
        {
            Roll_MIT.Stall_Yield_Triggered = false;
            Roll_MIT.Stall_Timer_Ms = 0U;
        }
        float lead_err = Normalize_Angle_Radian_PI_to_PI(Target_Roll_Radian - Gripper_Data.Now_Roll_Radian) +
                         __Delta_Roll_Radian;
        Math_Constrain(&lead_err, -Roll_MIT.Roll_Max_Lead_Radian, Roll_MIT.Roll_Max_Lead_Radian);
        Target_Roll_Radian = Normalize_Angle_Radian_PI_to_PI(Gripper_Data.Now_Roll_Radian + lead_err);
    }
}

void Class_Gripper::Calculate_Kinematics()
{
    // 电机轴数据先经外啮合传动换算为旋转齿轮数据，再参与机构解算
    const float now_dm_radian = DM_Motor_Rotary.Get_Now_Multi_Turn_Radian();
    const float dm_to_roll_scale = Mechanics_Const.Direction_DM2ROLL * Mechanics_Const.Gear_Ratio_DM2ROLL;
    Now_Roll_Total_Radian = dm_to_roll_scale * now_dm_radian;
    Now_Roll_Gear_Omega_Radian = dm_to_roll_scale * DM_Motor_Rotary.Get_Now_Omega();

    // 正运动学解算（DJI 轴先经 Direction_DJI2CLAMP 映射到夹持机构坐标系）
    const float now_dji_gear_radian = Mechanics_Const.Direction_DJI2CLAMP * DJI_Motor_Clamp.Get_Now_Radian();
    const float now_dji_gear_omega = Mechanics_Const.Direction_DJI2CLAMP * DJI_Motor_Clamp.Get_Now_Omega_Radian();
    Gripper_Data.Now_Roll_Radian = Normalize_Angle_Radian_PI_to_PI(Now_Roll_Total_Radian);
    Gripper_Data.Now_Roll_Omega_Radian = Now_Roll_Gear_Omega_Radian;
    Gripper_Data.Now_Clamp_Radian = now_dji_gear_radian - Now_Roll_Total_Radian;
    Gripper_Data.Now_Clamp_Omega_Radian = now_dji_gear_omega - Now_Roll_Gear_Omega_Radian;
    Roll_Follow_Omega_LPF += Roll_Follow_LPF_Alpha * (Now_Roll_Gear_Omega_Radian - Roll_Follow_Omega_LPF);
}

void Class_Gripper::Reset_Roll_Motion_State()
{
    Target_Roll_Radian = Gripper_Data.Now_Roll_Radian;
    Clamp_Hold_Roll_Total_Radian = Now_Roll_Total_Radian;
    Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
    Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
    Roll_MIT.Stall_Timer_Ms = 0U;
    Roll_MIT.Stall_Yield_Triggered = false;
}

void Class_Gripper::Restore_Roll_After_Opening()
{
    if (Gripper_Control_Type == Gripper_Control_Type_ENABLE)
    {
        // 保留进入张开前锁定的 Roll 目标角，规划器从当前角无扰平滑回位
        Target_Roll_Radian = Normalize_Angle_Radian_PI_to_PI(Clamp_Hold_Roll_Total_Radian);
        Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
        Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
        Roll_MIT.Stall_Timer_Ms = 0U;
        Roll_MIT.Stall_Yield_Triggered = false;
    }
    else
    {
        Reset_Roll_Motion_State();
    }
}

void Class_Gripper::Update_Clamp_Transition(uint32_t period_ms)
{
    const uint8_t status_serial = Clamp_FSM.Get_Now_Status_Serial();
    Clamp_FSM.Status[status_serial].Time += period_ms;
    const uint32_t status_time_ms = Clamp_FSM.Status[status_serial].Time;
    const Enum_Gripper_Clamp_Status clamp_status = static_cast<Enum_Gripper_Clamp_Status>(status_serial);

    switch (clamp_status)
    {
        case Gripper_Clamp_Status_DISABLED:
        {
            Contact_Confirm_Time_Ms = 0U;
            if (Gripper_Clamp_Command == Gripper_Clamp_Command_CLOSE)
            {
                Reset_Roll_Motion_State();
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_CLAMP);
            }
            else
            {
                Clamp_Hold_Roll_Total_Radian = Now_Roll_Total_Radian;
                Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
                Roll_MIT.Stall_Timer_Ms = 0U;
                Roll_MIT.Stall_Yield_Triggered = false;
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_OPENING);
            }
            break;
        }

        case Gripper_Clamp_Status_CLAMP:
        {
            if (Gripper_Clamp_Command == Gripper_Clamp_Command_OPEN)
            {
                Clamp_Hold_Roll_Total_Radian = Now_Roll_Total_Radian;
                Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
                Roll_MIT.Stall_Timer_Ms = 0U;
                Roll_MIT.Stall_Yield_Triggered = false;
                Contact_Confirm_Time_Ms = 0U;
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_OPENING);
            }
            break;
        }

        case Gripper_Clamp_Status_OPENING:
        {
            if (Gripper_Clamp_Command == Gripper_Clamp_Command_CLOSE)
            {
                Restore_Roll_After_Opening();
                Contact_Confirm_Time_Ms = 0U;
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_CLAMP);
                break;
            }

            // 进入状态的前 Ignore_Time_Ms 不进行触限位判定，待电流稳定后再检测堵转
            const float now_dji_gear_current = Mechanics_Const.Direction_DJI2CLAMP * DJI_Motor_Clamp.Get_Now_Torque();
            if ((status_time_ms >= Clamp_Param.Ignore_Time_Ms) &&
                (fabsf(Gripper_Data.Now_Clamp_Omega_Radian) < Clamp_Param.Open_Stall_Omega) &&
                (-now_dji_gear_current >= Clamp_Param.Open_Stall_Current))
            {
                Contact_Confirm_Time_Ms += static_cast<uint16_t>(period_ms);
            }
            else
            {
                Contact_Confirm_Time_Ms = 0U;
            }

            // 触限位确认完成或超时兜底（超时原地锚定进 OPENED，避免状态机死锁）
            if ((status_time_ms >= Clamp_Param.Open_Timeout_Ms) ||
                (Contact_Confirm_Time_Ms >= Clamp_Param.Confirm_Time_Ms))
            {
                Open_Anchor_Clamp_Radian = Gripper_Data.Now_Clamp_Radian;
                Open_Decouple_Current_LPF = Clamp_Param.Spring_Current;
                Contact_Confirm_Time_Ms = 0U;
                Restore_Roll_After_Opening();
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_OPENED);
            }
            break;
        }

        case Gripper_Clamp_Status_OPENED:
        {
            if (Gripper_Clamp_Command == Gripper_Clamp_Command_CLOSE)
            {
                // 从 OPENED 切入 CLAMP 时不重置正在旋转的 Roll 目标与规划器，允许边转边闭合
                Contact_Confirm_Time_Ms = 0U;
                Clamp_FSM.Set_Status(Gripper_Clamp_Status_CLAMP);
            }
            break;
        }

        default:
        {
            Clamp_FSM.Set_Status(Gripper_Clamp_Status_DISABLED);
            break;
        }
    }
}

void Class_Gripper::Disable_Motors_Output()
{
    Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
    DM_Motor_Rotary.Set_DM_Control_Status(DM_Motor_Control_Status_DISABLE);
    DM_Motor_Rotary.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_OMEGA);
    DM_Motor_Rotary.Set_MIT_K_P(0.0f);
    DM_Motor_Rotary.Set_MIT_K_D(0.0f);
    DM_Motor_Rotary.Set_Target_Angle(0.0f);
    DM_Motor_Rotary.Set_Target_Omega(0.0f);
    DM_Motor_Rotary.Set_Target_Torque(0.0f);
    DJI_Motor_Clamp.Set_Out(0.0f);

    Roll_MIT.Now_Roll_Ctrl_Torque = 0.0f;
    Roll_MIT.Now_Roll_Friction_Torque = 0.0f;
    Roll_MIT.Now_Clamp_Decouple_Torque = 0.0f;
    Roll_MIT.Now_DM_Cmd_Torque = 0.0f;
}

float Class_Gripper::Compute_Clamp_Output(Enum_Gripper_Clamp_Status clamp_status, uint32_t status_time_ms)
{
    const float dji_dir = Mechanics_Const.Direction_DJI2CLAMP;
    const float now_dji_gear_omega = dji_dir * DJI_Motor_Clamp.Get_Now_Omega_Radian();
    const float now_clamp_omega_filt = now_dji_gear_omega - Roll_Follow_Omega_LPF;

    float clamp_base_current = 0.0f;
    float u_clamp = 0.0f;
    switch (clamp_status)
    {
        case Gripper_Clamp_Status_CLAMP:
        {
            // 对可在线调节的 Target_Clamp_Current 施加非负安全限幅，防止误设负数导致松爪
            float target_clamp_cmd = Clamp_Param.Target_Clamp_Current;
            Math_Constrain(&target_clamp_cmd, 0.0f, Clamp_Param.Output_Max);

            float ramp_ratio = static_cast<float>(status_time_ms) / static_cast<float>(Clamp_Param.Clamp_Ramp_Time_Ms);
            Math_Constrain(&ramp_ratio, 0.0f, 1.0f);
            const float target_clamp_base = target_clamp_cmd * ramp_ratio;
            if (now_clamp_omega_filt > 0.0f)
            {
                // 弹簧自然合拢阶段（相对闭合速度 > 0）：按速度衰减主动助力，靠弹簧温和闭合不砸矿石
                float close_ratio = 1.0f - now_clamp_omega_filt / Clamp_Param.Close_Soft_Omega;
                Math_Constrain(&close_ratio, 0.0f, 1.0f);
                u_clamp = target_clamp_base * close_ratio;
                clamp_base_current = u_clamp;
            }
            else
            {
                // 夹紧保持或抵御负向冲击阶段：输出下限严格 >= 0 绝不反向拉松，遇阻尼滞后时自动补足随动电流
                clamp_base_current = target_clamp_base;
                u_clamp = target_clamp_base + Clamp_Param.Omega_Kp * (-now_clamp_omega_filt);
                Math_Constrain(&u_clamp, 0.0f, Clamp_Param.Output_Max);
            }
            break;
        }

        case Gripper_Clamp_Status_OPENING:
        {
            clamp_base_current = Clamp_Param.Spring_Current;
            u_clamp = Clamp_Param.Spring_Current +
                      Clamp_Param.Omega_Kp * (Clamp_Param.Open_Omega - now_clamp_omega_filt);
            Math_Constrain(&u_clamp, -Clamp_Param.Opening_Current_Max, 1000.0f);
            break;
        }

        case Gripper_Clamp_Status_OPENED:
        {
            // 局部相对开合位置 φ_c 闭环保持 + 低通前馈，防止旋转时夹爪越转越合
            const float clamp_pos_err = Open_Anchor_Clamp_Radian - Gripper_Data.Now_Clamp_Radian;
            float open_hold_base = Clamp_Param.Spring_Current + Clamp_Param.Open_Hold_Kp * clamp_pos_err;
            Math_Constrain(&open_hold_base, -Clamp_Param.Open_Hold_Current_Max, 500.0f);
            Open_Decouple_Current_LPF += Open_Decouple_LPF_Alpha * (open_hold_base - Open_Decouple_Current_LPF);
            clamp_base_current = Open_Decouple_Current_LPF;

            u_clamp = open_hold_base + Clamp_Param.Omega_Kp * (-now_clamp_omega_filt);
            Math_Constrain(&u_clamp, -Clamp_Param.Output_Max, Clamp_Param.Output_Max);
            break;
        }

        default:
        {
            clamp_base_current = 0.0f;
            u_clamp = 0.0f;
            break;
        }
    }

    float dji_out = dji_dir * u_clamp;
    Math_Constrain(&dji_out, -Clamp_Param.Output_Max, Clamp_Param.Output_Max);
    DJI_Motor_Clamp.Set_Out(dji_out);
    return clamp_base_current;
}

void Class_Gripper::Update_Roll_Stall_Yield(float roll_error_rad, float roll_ctrl_torque,
                                            float active_roll_max_torque, uint32_t period_ms)
{
    if (!Roll_MIT.Stall_Yield_Enable || (active_roll_max_torque <= 1e-4f))
    {
        Roll_MIT.Stall_Timer_Ms = 0U;
        return;
    }

    if ((fabsf(roll_error_rad) >= Roll_MIT.Stall_Angle_Error_Rad) &&
        (fabsf(Gripper_Data.Now_Roll_Omega_Radian) <= Roll_MIT.Stall_Omega_Rad) &&
        ((fabsf(roll_ctrl_torque) >= Roll_MIT.Stall_Torque_Ratio * active_roll_max_torque) || DM_Over_Temp_Alarm))
    {
        Roll_MIT.Stall_Timer_Ms += static_cast<uint16_t>(period_ms);
        if (Roll_MIT.Stall_Timer_Ms >= Roll_MIT.Stall_Confirm_Time_Ms)
        {
            // 对抗堵转超时：将目标角与规划器同步到当前角泄力，避免持续顶牛过热
            Target_Roll_Radian = Gripper_Data.Now_Roll_Radian;
            Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
            Roll_MIT.Stall_Timer_Ms = 0U;
            Roll_MIT.Stall_Yield_Triggered = true;
        }
    }
    else
    {
        Roll_MIT.Stall_Timer_Ms = (Roll_MIT.Stall_Timer_Ms > Roll_MIT.Stall_Decay_Step_Ms) ?
                                  (Roll_MIT.Stall_Timer_Ms - Roll_MIT.Stall_Decay_Step_Ms) : 0U;
    }
}

void Class_Gripper::Compute_Roll_MIT_Output(Enum_Gripper_Clamp_Status clamp_status, float clamp_base_current)
{
    const float dm_to_roll_scale = Mechanics_Const.Direction_DM2ROLL * Mechanics_Const.Gear_Ratio_DM2ROLL;
    // 仅前馈 M2006 静态基础夹持/弹簧力矩，严禁引入随动速度项或实时反馈电流，避免双电机互相激励振荡
    const float clamp_decouple_torque = Roll_MIT.Clamp_Decouple_Gain * (clamp_base_current / M2006_TORQUE_TO_CURRENT);

    float roll_ctrl_torque = 0.0f;
    float roll_friction_torque = 0.0f;
    float target_dm_omega = 0.0f;
    float active_dm_kd = Roll_MIT.DM_Kd;

    if ((clamp_status == Gripper_Clamp_Status_CLAMP) ||
        (clamp_status == Gripper_Clamp_Status_OPENED))
    {
        if (Gripper_Control_Type == Gripper_Control_Type_FREEDRIVE)
        {
            // 自由拖动：同步目标与规划器至当前位置保证无扰接管，关断 Roll 刚度；
            // CLAMP 保持原有 DM_Kd 抑制闭合反冲与持物晃动，OPENED 使用轻阻尼 DM_Kd_Freedrive
            Target_Roll_Radian = Gripper_Data.Now_Roll_Radian;
            Clamp_Hold_Roll_Total_Radian = Now_Roll_Total_Radian;
            Roll_Planner.Reset(Now_Roll_Total_Radian, 0.0f, 0.0f);
            Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
            Roll_MIT.Stall_Timer_Ms = 0U;
            Roll_MIT.Stall_Yield_Triggered = false;
            roll_ctrl_torque = 0.0f;
            target_dm_omega = 0.0f;
            active_dm_kd = (clamp_status == Gripper_Clamp_Status_CLAMP) ? Roll_MIT.DM_Kd : Roll_MIT.DM_Kd_Freedrive;
        }
        else
        {
            Target_Roll_Radian = Normalize_Angle_Radian_PI_to_PI(Target_Roll_Radian);
            const float delta_roll = Normalize_Angle_Radian_PI_to_PI(Target_Roll_Radian - Gripper_Data.Now_Roll_Radian);
            const float q_cmd = Now_Roll_Total_Radian + delta_roll;

            Roll_Planner.Set_V_Max(Target_Roll_Omega_Radian);
            Roll_Planner.Step(q_cmd, Gripper_Control_Period_S);

            const float roll_err = Roll_Planner.Get_Position() - Now_Roll_Total_Radian;
            const float roll_vel_ref = Roll_Planner.Get_Velocity();
            if (Roll_MIT.Roll_Friction_Enable &&
                (Roll_MIT.Roll_Coulomb_Torque > 0.0f || Roll_MIT.Roll_Viscous_Coeff > 0.0f))
            {
                const float v_s = (Roll_MIT.Roll_Friction_Smooth_Omega > 1e-3f) ? Roll_MIT.Roll_Friction_Smooth_Omega : 1e-3f;
                roll_friction_torque = Roll_MIT.Roll_Coulomb_Torque * tanhf(roll_vel_ref / v_s) +
                                       Roll_MIT.Roll_Viscous_Coeff * roll_vel_ref;
            }
            float roll_dob_torque = 0.0f;
            if (!Roll_MIT.Stall_Yield_Triggered)
            {
                // DM_Kd 为电机轴阻尼，折算到 Roll 输出轴需除以 dm_to_roll_scale^2
                const float roll_kd_equiv = Roll_MIT.DM_Kd / (dm_to_roll_scale * dm_to_roll_scale);
                const float roll_tau_pd = Roll_MIT.Roll_Kp * roll_err +
                                          roll_kd_equiv * (roll_vel_ref - Now_Roll_Gear_Omega_Radian);
                roll_dob_torque = Roll_DOB.Update(roll_tau_pd, Now_Roll_Gear_Omega_Radian,
                                                  roll_vel_ref, Gripper_Control_Period_S);
            }
            else
            {
                Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, roll_vel_ref);
            }
            roll_ctrl_torque = Roll_MIT.Roll_Kp * roll_err + roll_friction_torque + roll_dob_torque;
            Math_Constrain(&roll_ctrl_torque, -Roll_MIT.Roll_Max_Torque, Roll_MIT.Roll_Max_Torque);

            Update_Roll_Stall_Yield(delta_roll, roll_ctrl_torque, Roll_MIT.Roll_Max_Torque, Gripper_Control_Period_Ms);
            if (Roll_MIT.Stall_Yield_Triggered)
            {
                Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
                roll_friction_torque = 0.0f;
                roll_ctrl_torque = Roll_MIT.Roll_Kp * (Roll_Planner.Get_Position() - Now_Roll_Total_Radian);
                Math_Constrain(&roll_ctrl_torque, -Roll_MIT.Roll_Max_Torque, Roll_MIT.Roll_Max_Torque);
            }
            target_dm_omega = Roll_Planner.Get_Velocity() / dm_to_roll_scale;
            active_dm_kd = Roll_MIT.DM_Kd;
        }
    }
    else
    {
        // OPENING 张开过渡态：使用独立高刚度与强阻尼锁止进入张开时的总角，避免被 M2006 撞限位推偏
        Roll_Planner.Reset(Clamp_Hold_Roll_Total_Radian, 0.0f, 0.0f);
        Roll_DOB.Reset(Now_Roll_Gear_Omega_Radian, 0.0f);
        Roll_MIT.Stall_Timer_Ms = 0U;
        const float hold_err = Clamp_Hold_Roll_Total_Radian - Now_Roll_Total_Radian;
        roll_ctrl_torque = Roll_MIT.Roll_Hold_Kp * hold_err;
        Math_Constrain(&roll_ctrl_torque, -Roll_MIT.Roll_Hold_Max_Torque, Roll_MIT.Roll_Hold_Max_Torque);
        target_dm_omega = 0.0f;
        active_dm_kd = Roll_MIT.DM_Hold_Kd;
    }

    // 折算到 DM3507 电机轴并施加热安全硬限幅
    float dm_torque = dm_to_roll_scale * (roll_ctrl_torque - clamp_decouple_torque);
    Math_Constrain(&dm_torque, -Roll_MIT.DM_Torque_Safe_Max, Roll_MIT.DM_Torque_Safe_Max);
    Math_Constrain(&active_dm_kd, 0.0f, 5.0f);

    Roll_MIT.Now_Roll_Ctrl_Torque = roll_ctrl_torque;
    Roll_MIT.Now_Roll_Friction_Torque = roll_friction_torque;
    Roll_MIT.Now_Clamp_Decouple_Torque = clamp_decouple_torque;
    Roll_MIT.Now_DM_Cmd_Torque = dm_torque;

    DM_Motor_Rotary.Set_DM_Control_Status(DM_Motor_Control_Status_ENABLE);
    DM_Motor_Rotary.Set_DM_Motor_Control_Method(DM_Motor_Control_Method_MIT_OMEGA);
    DM_Motor_Rotary.Set_MIT_K_P(0.0f);
    DM_Motor_Rotary.Set_MIT_K_D(active_dm_kd);
    DM_Motor_Rotary.Set_Target_Angle(0.0f);
    DM_Motor_Rotary.Set_Target_Omega(target_dm_omega);
    DM_Motor_Rotary.Set_Target_Torque(dm_torque);
}

void Class_Gripper::TIM_Calculate_PeriodElapsedCallback()
{
    Calculate_Kinematics();

    const bool dm_online = (DM_Motor_Rotary.Get_DM_Motor_Status() == DM_Motor_Status_ENABLE);
    const bool dji_online = (DJI_Motor_Clamp.Get_DJI_Motor_Status() == DJI_Motor_Status_ENABLE);

    // 达妙线圈过温迟滞报警（用于蜂鸣器提示，并与 Roll 力矩阈值取或参与堵转让步判定）
    if (!dm_online)
    {
        DM_Over_Temp_Alarm = false;
    }
    else
    {
        const float rotor_temp = DM_Motor_Rotary.Get_Now_Rotor_Temperature();
        if (rotor_temp >= Roll_MIT.DM_Over_Temp_On_Celsius)
        {
            DM_Over_Temp_Alarm = true;
        }
        else if (rotor_temp <= Roll_MIT.DM_Over_Temp_Off_Celsius)
        {
            DM_Over_Temp_Alarm = false;
        }
    }

    // 达妙硬件故障码检测：使能态立即锁存为 ERROR 并无扰复位 Roll 运动态
    bool gripper_active = (Gripper_Control_Type == Gripper_Control_Type_ENABLE) ||
                          (Gripper_Control_Type == Gripper_Control_Type_FREEDRIVE);
    const Enum_DM_Motor_ErrorCode dm_err = DM_Motor_Rotary.Get_ErrorCode();
    if (dm_online && (dm_err != ERROR_Disabled) && (dm_err != ERROR_Enabled))
    {
        Last_DM_Error_Code = dm_err;
        if (gripper_active)
        {
            Gripper_Control_Type = Gripper_Control_Type_ERROR;
            gripper_active = false;
            Reset_Roll_Motion_State();
        }
    }

    // 单次前置拦截：掉线 / 失能 / ERROR
    if (!dm_online || !dji_online || !gripper_active)
    {
        Contact_Confirm_Time_Ms = 0U;
        Roll_Follow_Omega_LPF = 0.0f;
        Open_Decouple_Current_LPF = Clamp_Param.Spring_Current;
        if (!dm_online)
        {
            Now_Roll_Total_Radian = 0.0f;
        }
        Reset_Roll_Motion_State();
        if (Get_Gripper_Clamp_Status() != Gripper_Clamp_Status_DISABLED)
        {
            Clamp_FSM.Set_Status(Gripper_Clamp_Status_DISABLED);
        }
        Disable_Motors_Output();
        DM_Motor_Rotary.TIM_Process_PeriodElapsedCallback();
        return;
    }

    if (!DM_Motor_Rotary.Get_Radian_Initialized())
    {
        Disable_Motors_Output();
        DM_Motor_Rotary.TIM_Process_PeriodElapsedCallback();
        return;
    }

    // 状态计时推进与迁移
    Update_Clamp_Transition(Gripper_Control_Period_Ms);

    // 重新读取跳转后的状态与计时（刚发生状态跳转的当拍 status_time_ms 为 0）
    const uint8_t status_serial = Clamp_FSM.Get_Now_Status_Serial();
    const uint32_t status_time_ms = Clamp_FSM.Status[status_serial].Time;
    const Enum_Gripper_Clamp_Status clamp_status = static_cast<Enum_Gripper_Clamp_Status>(status_serial);
    if (clamp_status == Gripper_Clamp_Status_DISABLED)
    {
        Disable_Motors_Output();
        DM_Motor_Rotary.TIM_Process_PeriodElapsedCallback();
        return;
    }

    const float clamp_base_current = Compute_Clamp_Output(clamp_status, status_time_ms);
    Compute_Roll_MIT_Output(clamp_status, clamp_base_current);
    DM_Motor_Rotary.TIM_Process_PeriodElapsedCallback();
}
