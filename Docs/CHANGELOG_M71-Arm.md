# Changelog — M71-Arm

All notable changes to the M71 6-DOF robotic arm firmware (`M71-Arm/stable`) are documented in this file.

## [M71-Arm-v0.2.0] - 2026-12-31

### Added
- **通用二阶串联动量扰动观测器（`alg_dob`）**：新增 `Class_Momentum_DOB`（零 HAL/CMSIS 依赖），支持无微分动量观测、二级一阶低通高频滚降、限幅抗积分饱和与无扰复位。
- **6 轴位置控制接入二阶串联 DOB 与摩擦前馈**：
  - J1～J5（`Class_Joint_DM_Motor`）与 J6 差动夹爪 Roll 轴（`Class_Gripper`）在 `POSITION` 模式接入参考速度平滑摩擦前馈及二阶串联 DOB；
  - `DISABLE`、`FREEDRIVE` 以及夹爪 `OPENING` / 堵转让步状态均自动关闭并无扰复位 DOB。
- **URDF 逆动力学分项输出接口**：`Class_URDF_Dynamics::RNEA` 新增 `Struct_URDF_Dynamics_Result`（重力 `gravity`、科氏 `coriolis`、惯性 `inertial`、总力矩 `total`），保留无状态 `const` 双重载接口并精简内部状态。
- **辨识与测试脚本归档（`Tools/M71Arm/`）**：新增并归类 OpenOCD 夹爪/6 轴摩擦辨识脚本与 USB CDC 500 Hz 扫频采集脚本。

### Changed
- **旋转夹爪架构与控制重构**：切换为 MIT 阻抗解耦控制，精简四态张合状态机（`DISABLED` / `CLAMP` / `OPENING` / `OPENED`），增加 DM3507 线圈过温与堵转让步或条件保护，收拢 `crt_arm` / `crt_gripper` / `ita_chariot` 跨层接口；实测修正 J6 差动解耦增益为 `1.10`。
- **URDF 模型实测等密度标定与完整前馈**：按空载/带载实测对连杆及负载做等密度质量与惯量张量标定（`L2 × 1.28`、`L3~L6 × 1.20`、`TCP_Link → 0.40 kg`，适配 `400 g ± 50 g` 实际负载）；位置模式接入分项 RNEA 前馈（`Gravity_Comp_Gain` 仅作用于重力项，默认 `1.0`）。
- **仓库清理**：移除历史误跟踪的 `Tools/__pycache__/*.pyc`，并在 `.gitignore` 中新增 `Tools/test_outputs/`、`__pycache__/` 与 `*.pyc`。

### Fixed
- **夹爪 M2006 CAN ID 变更**：将 M2006 电机由 ID 4（反馈 `0x204` / 发送 `0x200`）修改为 ID 7（反馈 `0x207` / 发送 `0x1FF`）。
- **USB CDC 驱动防护修复（`usbd_cdc_if.c`）**：补齐 `CDC_SET_LINE_CODING` / `CDC_GET_LINE_CODING` 响应，`CDC_Receive_HS` 增加缓冲区长度截断与回调判空，`CDC_Transmit_HS` 增加 `USBD_STATE_CONFIGURED` 与 `hcdc != NULL` 防护。

---

## [M71-Arm-v0.1.0] - 2026-12-13

- 6 轴位置控制（J1～J5 `MIT_POSITION` + 三阶 C2 轨迹规划器 `Class_Pos_Planner` + J4/J5 S2325 柔顺寻限位回零）。
- URDF 逆动力学（`alg_urdf_dynamics`）重力前馈、`FREEDRIVE` 自由拖动模式与 `0.25 s` 负载渐变切换。
- 旋转夹爪基础控制、过温报警与任务层 CAN/蜂鸣器调度。
