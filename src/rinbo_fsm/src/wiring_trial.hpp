#pragma once
#include "manual_motion.hpp"
#include <optional>
#include <sstream>

// A wiring trial is deliberately separate from saved, calibrated Manual plans.
namespace rinbo_manual {
struct WiringTrial {
    size_t leg;
    enum Kind { Main, R3Sweep, ServoDelta, ServoTarget } kind;
    int value;
    bool servo() const { return kind == ServoDelta || kind == ServoTarget; }

    static WiringTrial parse(const std::string& name, const std::string& mode, const std::string& text) {
        auto at = std::find(names.begin(), names.end(), name);
        if (at == names.end()) throw std::runtime_error("Unknown wiring leg");
        size_t used = 0;
        int value = std::stoi(text, &used);
        if (used != text.size()) throw std::runtime_error("Wiring value must be an integer");
        Kind kind;
        if (mode == "main" && value >= -90 && value <= 90 && std::abs(value) >= 3) kind = Main;
        else if (mode == "r3_sweep" && name == "R3" && value == -90) kind = R3Sweep;
        else if (mode == "delta" && value >= -200 && value <= 200 && std::abs(value) >= 3) kind = ServoDelta;
        else if (mode == "target" && value >= 0 && value <= 65535) kind = ServoTarget;
        else throw std::runtime_error("Invalid wiring trial kind or range");
        return {static_cast<size_t>(at - names.begin()), kind, value};
    }
    Plan plan() const {
        Plan p;
        p.max_pwm = 80;
        p.max_speed = p.acceleration = 10;
        p.duration = 1;
        p.legs[leg] = {Mode::Relative, servo() ? 0.0 : static_cast<double>(value), 0.0};
        return p;
    }
    int servo_target(const std::array<uint32_t,6>& start) const {
        if (std::any_of(start.begin(), start.end(), [](auto n) { return n > 65535; }) ||
            std::all_of(start.begin(), start.end(), [](auto n) { return n == 0; }))
            throw std::runtime_error("ABAD encoder readback invalid");
        int current = static_cast<int>(start[leg]);
        int target = kind == ServoTarget ? value : current + value;
        int delta = std::abs(target-current);
        if (target < 0 || target > 65535 || delta < 3 || delta > 200)
            throw std::runtime_error("ABAD target must be 3..200 counts from current readback");
        return target;
    }
    template<class Command>
    Command servo_command(std::array<uint32_t,6> targets, int selected) const {
        Command cmd{};
        targets[leg] = static_cast<uint32_t>(selected);
        const std::array<decltype(&cmd.sl1),6> channels{&cmd.sl1,&cmd.sl2,&cmd.sl3,&cmd.sr1,&cmd.sr2,&cmd.sr3};
        for (size_t i=0; i<6; ++i) channels[i]->position_encoder = targets[i];
        cmd.servo_control_mode = 2;
        return cmd;
    }
};
}
