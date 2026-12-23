#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

#include "RMMotor.hpp"
#include "can.hpp"

// CAN1 物理总线保留原始反馈。仅供 GM6020 设备 1..4 共用。
// 使用 MODE_CURRENT 的归一化输入表示电压比例，不能用 MODE_TORQUE 估算实际力矩。
class SteerCAN final : public LibXR::CAN
{
    static constexpr uint32_t VOLTAGE_ID = 0x1FF;
    static constexpr int32_t VOLTAGE_LIMIT = 30000;
    static constexpr int32_t INPUT_LIMIT = GM6020_MAX_ABS_LSB;

 public:
    SteerCAN(LibXR::CAN& bus, const std::array<uint16_t, 4>& zero)
        : bus_(bus), zero_(zero)
    {
        auto receive = Callback::Create(
            [](bool in_isr, SteerCAN* self, const ClassicPack& frame)
            {
                if (frame.dlc != 8) {
                    return;
                }
                ClassicPack feedback = frame;
                const uint16_t raw = ReadWord(frame.data);
                const uint16_t offset = self->zero_[frame.id - GM6020_FB_ID_BASE];
                // 先去除机械零点，再由 RMMotor 对角度和转速统一反向。
                WriteWord(feedback.data, (raw + MOTOR_ENC_RES - offset) % MOTOR_ENC_RES);
                self->OnMessage(feedback, in_isr);
            },
            this);
        bus_.Register(receive, Type::STANDARD, FilterMode::ID_RANGE, GM6020_FB_ID_BASE, 0x208);
    }

    LibXR::ErrorCode AddMessage(const ClassicPack& frame) override
    {
        if (frame.type != Type::STANDARD || frame.id != GM6020_CTRL_ID_BASE ||
            frame.dlc != 8) {
            return LibXR::ErrorCode::ARG_ERR;
        }
        ClassicPack voltage = frame;
        voltage.id = VOLTAGE_ID;
        for (unsigned i = 0; i < 8; i += 2) {
            const int32_t cmd = static_cast<int16_t>(ReadWord(frame.data + i));
            const int32_t scaled =
                std::clamp(cmd, -INPUT_LIMIT, INPUT_LIMIT) * VOLTAGE_LIMIT / INPUT_LIMIT;
            WriteWord(voltage.data + i, static_cast<uint16_t>(scaled));
        }
        return bus_.AddMessage(voltage);
    }

    LibXR::ErrorCode SetConfig(const Configuration& cfg) override
    {
        return bus_.SetConfig(cfg);
    }

    uint32_t GetClockFreq() const override { return bus_.GetClockFreq(); }

    LibXR::ErrorCode GetErrorState(ErrorState& state) const override
    {
        return bus_.GetErrorState(state);
    }

 private:
    static uint16_t ReadWord(const uint8_t* data)
    {
        return static_cast<uint16_t>((data[0] << 8) | data[1]);
    }

    static void WriteWord(uint8_t* data, uint16_t word)
    {
        data[0] = static_cast<uint8_t>(word >> 8);
        data[1] = static_cast<uint8_t>(word);
    }

    LibXR::CAN& bus_;
    const std::array<uint16_t, 4> zero_;
};
