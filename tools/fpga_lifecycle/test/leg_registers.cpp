#include <fpga_handler.hpp>
#include <algorithm>
#include <cassert>

// Compare the addresses resolved by the real driver with NI's named registers.
#define REG(name) NiFpga_FPGA_POWER_RS485_v2_##name
#define CHANNELS(name) { REG(name), REG(name##2), REG(name##3), REG(name##4), REG(name##5), REG(name##6) }

template <typename Register>
void check_main(const Register (&legs)[6], const Register (&channels)[6]) {
    const int expected[] = {2, 1, 0, 5, 4, 3};  // L1,L2,L3,R1,R2,R3
    for (int leg = 0; leg < 6; ++leg)
        assert(legs[leg] == channels[expected[leg]]);
}

int main() {
    ModuleIO io(0, 0);  // Register lookup only. No FPGA session is opened.
    check_main(io.r_en_, CHANNELS(ControlBool_EN));
    check_main(io.r_dir_, CHANNELS(ControlBool_DIR));
    check_main(io.r_iv_, CHANNELS(ControlU16_input_voltage));
    check_main(io.r_state_, CHANNELS(ControlBool_state));
    check_main(io.r_rp_, CHANNELS(ControlBool_ResetPosition));
    check_main(io.r_ep_, CHANNELS(IndicatorI32_EncoderPosition));
    check_main(io.r_he_, CHANNELS(IndicatorBool_Hall_effect));
    check_main(io.r_tc_, CHANNELS(IndicatorU32_tickscount));
    const uint32_t targets[] = {
        REG(ControlU16_L1PositionBus1), REG(ControlU16_L2PositionBus2), REG(ControlU16_L3PositionBus3),
        REG(ControlU16_R1PositionBus1), REG(ControlU16_R2PositionBus2), REG(ControlU16_R3PositionBus3)
    };
    const uint32_t encoders[] = {
        REG(IndicatorU16_ID1EncoderBus1), REG(IndicatorU16_ID1EncoderBus2), REG(IndicatorU16_ID1EncoderBus3),
        REG(IndicatorU16_ID2EncoderBus1), REG(IndicatorU16_ID2EncoderBus2), REG(IndicatorU16_ID2EncoderBus3)
    };
    assert(std::equal(targets, targets + 6, io.r_position_bus_));
    assert(std::equal(encoders, encoders + 6, io.r_position_encoder_));
}
