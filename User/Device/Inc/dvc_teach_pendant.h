/**
 * @file dvc_teach_pendant.h
 * @brief 示教器串口单向接收驱动（UART7, 115200 8N1, 100Hz）。
 */

#ifndef DVC_TEACH_PENDANT_H
#define DVC_TEACH_PENDANT_H

#include <stdint.h>

constexpr uint8_t TEACH_PENDANT_FRAME_HEAD_0 = 0xA5U;
constexpr uint8_t TEACH_PENDANT_FRAME_HEAD_1 = 0x5AU;
constexpr uint8_t TEACH_PENDANT_ABS_JOINT_COUNT = 5U;
constexpr uint16_t TEACH_PENDANT_FRAME_LENGTH = 2U + TEACH_PENDANT_ABS_JOINT_COUNT * 4U + 4U + 1U;

enum Enum_Teach_Pendant_Status : uint8_t
{
    Teach_Pendant_Status_OFFLINE = 0,
    Teach_Pendant_Status_ONLINE,
};

struct Struct_Teach_Pendant_Data
{
    float Joint_Radian[TEACH_PENDANT_ABS_JOINT_COUNT];
    float Last_J5_Delta;
    uint32_t Valid_Frame_Count;
    uint32_t Checksum_Error_Count;
    uint32_t Invalid_Value_Count;
};

class Class_Teach_Pendant
{
public:
    void Init();

    // 流式解析传入的串口字节，成功解出至少一帧有效数据时返回 true
    bool UART_RxCpltCallback(const uint8_t *rx_data, uint16_t length);
    // 每 50ms 调用一次，连续 3 拍（150ms）无有效帧判定离线
    void TIM1msMod50_Alive_PeriodElapsedCallback();

    Enum_Teach_Pendant_Status Get_Connection_Status() const { return Connection_Status; }
    bool Has_Valid_Frame() const { return Data.Valid_Frame_Count > 0U; }
    float Get_Joint_Radian(uint8_t index) const;
    float Get_Last_J5_Delta() const { return Data.Last_J5_Delta; }
    float Get_Pending_J5_Delta() const { return Pending_J5_Delta; }
    float Consume_J5_Delta();
    void Clear_Pending_J5_Delta();
    const Struct_Teach_Pendant_Data &Get_Data() const { return Data; }

private:
    static constexpr uint16_t Rx_Cache_Capacity = TEACH_PENDANT_FRAME_LENGTH * 3U;
    static constexpr uint8_t Offline_Tick_Threshold = 3U;

    uint8_t Rx_Cache[Rx_Cache_Capacity] = {};
    uint16_t Rx_Cache_Length = 0U;
    Struct_Teach_Pendant_Data Data = {};
    float Pending_J5_Delta = 0.0f;
    Enum_Teach_Pendant_Status Connection_Status = Teach_Pendant_Status_OFFLINE;
    uint32_t Alive_Flag = 0U;
    uint32_t Pre_Alive_Flag = 0U;
    uint8_t Offline_Tick_Count = Offline_Tick_Threshold;
};

#endif
