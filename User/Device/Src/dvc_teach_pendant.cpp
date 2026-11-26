/**
 * @file dvc_teach_pendant.cpp
 * @brief 示教器串口单向接收驱动实现。
 */

#include "dvc_teach_pendant.h"

#include <cmath>
#include <cstring>

void Class_Teach_Pendant::Init()
{
    *this = Class_Teach_Pendant{};
}

float Class_Teach_Pendant::Get_Joint_Radian(uint8_t index) const
{
    return (index < TEACH_PENDANT_ABS_JOINT_COUNT) ? Data.Joint_Radian[index] : 0.0f;
}

float Class_Teach_Pendant::Consume_J5_Delta()
{
    const float delta = Pending_J5_Delta;
    Pending_J5_Delta = 0.0f;
    return delta;
}

void Class_Teach_Pendant::Clear_Pending_J5_Delta()
{
    Pending_J5_Delta = 0.0f;
}

bool Class_Teach_Pendant::UART_RxCpltCallback(const uint8_t *rx_data, uint16_t length)
{
    if (rx_data == nullptr || length == 0U)
    {
        return false;
    }

    if (length > Rx_Cache_Capacity)
    {
        rx_data += (length - Rx_Cache_Capacity);
        length = Rx_Cache_Capacity;
        Rx_Cache_Length = 0U;
    }
    else if (static_cast<uint32_t>(Rx_Cache_Length) + length > Rx_Cache_Capacity)
    {
        const uint16_t keep = Rx_Cache_Capacity - length;
        if (keep > 0U)
        {
            std::memmove(Rx_Cache, Rx_Cache + (Rx_Cache_Length - keep), keep);
        }
        Rx_Cache_Length = keep;
    }

    std::memcpy(Rx_Cache + Rx_Cache_Length, rx_data, length);
    Rx_Cache_Length = static_cast<uint16_t>(Rx_Cache_Length + length);

    bool decoded_any = false;
    uint16_t offset = 0U;

    while ((Rx_Cache_Length - offset) >= TEACH_PENDANT_FRAME_LENGTH)
    {
        if (Rx_Cache[offset] != TEACH_PENDANT_FRAME_HEAD_0 ||
            Rx_Cache[offset + 1U] != TEACH_PENDANT_FRAME_HEAD_1)
        {
            ++offset;
            continue;
        }

        uint8_t checksum = 0U;
        for (uint16_t i = 0U; i < (TEACH_PENDANT_FRAME_LENGTH - 1U); ++i)
        {
            checksum = static_cast<uint8_t>(checksum + Rx_Cache[offset + i]);
        }

        if (checksum != Rx_Cache[offset + TEACH_PENDANT_FRAME_LENGTH - 1U])
        {
            ++Data.Checksum_Error_Count;
            ++offset;
            continue;
        }

        float abs_angles[TEACH_PENDANT_ABS_JOINT_COUNT] = {};
        for (uint8_t i = 0U; i < TEACH_PENDANT_ABS_JOINT_COUNT; ++i)
        {
            std::memcpy(&abs_angles[i], &Rx_Cache[offset + 2U + i * 4U], sizeof(float));
        }

        float j5_delta = 0.0f;
        std::memcpy(&j5_delta, &Rx_Cache[offset + 2U + TEACH_PENDANT_ABS_JOINT_COUNT * 4U], sizeof(float));

        bool values_valid = std::isfinite(j5_delta);
        for (uint8_t i = 0U; i < TEACH_PENDANT_ABS_JOINT_COUNT; ++i)
        {
            if (!std::isfinite(abs_angles[i]))
            {
                values_valid = false;
                break;
            }
        }

        if (!values_valid)
        {
            ++Data.Invalid_Value_Count;
            ++offset;
            continue;
        }

        for (uint8_t i = 0U; i < TEACH_PENDANT_ABS_JOINT_COUNT; ++i)
        {
            Data.Joint_Radian[i] = abs_angles[i];
        }
        Data.Last_J5_Delta = j5_delta;
        Pending_J5_Delta += j5_delta;
        ++Data.Valid_Frame_Count;
        ++Alive_Flag;
        decoded_any = true;
        offset = static_cast<uint16_t>(offset + TEACH_PENDANT_FRAME_LENGTH);
    }

    const uint16_t remaining = static_cast<uint16_t>(Rx_Cache_Length - offset);
    if (remaining > 0U && offset > 0U)
    {
        std::memmove(Rx_Cache, Rx_Cache + offset, remaining);
    }
    Rx_Cache_Length = remaining;

    return decoded_any;
}

void Class_Teach_Pendant::TIM1msMod50_Alive_PeriodElapsedCallback()
{
    if (Alive_Flag != Pre_Alive_Flag)
    {
        Offline_Tick_Count = 0U;
        Connection_Status = Teach_Pendant_Status_ONLINE;
    }
    else
    {
        if (Offline_Tick_Count < Offline_Tick_Threshold)
        {
            ++Offline_Tick_Count;
        }
        if (Offline_Tick_Count >= Offline_Tick_Threshold)
        {
            Connection_Status = Teach_Pendant_Status_OFFLINE;
        }
    }
    Pre_Alive_Flag = Alive_Flag;
}
