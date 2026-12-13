#pragma once
#include <charconv>
#include <cstdint>
#include <string>
#include <string_view>

namespace rinbo_fsm {
// epoch=0 denotes diagnostics, never a measured angle usable for control.
// Driver nonce tracks process lifetime. Epoch tracks continuous sensor power.
struct SensorFrame {
    uint64_t driver=0, stamp=0, epoch=0;
    static bool parse(std::string_view id, SensorFrame& out) {
        if (id.substr(0,4)!="acq:") return false;
        id.remove_prefix(4);
        SensorFrame f;
        for (auto dst : {&f.driver,&f.stamp,&f.epoch}) {
            if (id.empty()) return false;
            auto end=id.data()+id.size();
            auto r=std::from_chars(id.data(),end,*dst);
            if (r.ec!=std::errc{}) return false;
            if (dst==&f.epoch) {
                if (r.ptr!=end) return false;
            } else {
                if (r.ptr==end || *r.ptr!=':') return false;
                id.remove_prefix(r.ptr-id.data()+1);
            }
        }
        if (!f.driver || !f.stamp || f.epoch>f.stamp) return false;
        out=f;
        return true;
    }
    std::string identity() const {
        return std::to_string(driver)+":"+std::to_string(epoch);
    }
};
}
