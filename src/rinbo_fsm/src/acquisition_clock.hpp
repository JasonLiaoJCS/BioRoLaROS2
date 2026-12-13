#pragma once
#include <charconv>
#include <cstdint>
#include <string_view>

namespace rinbo_fsm {
// A driver process nonce and CLOCK_MONOTONIC at the start of the six reads.
// Never subtract this from a ROS timestamp. An old driver has no such clock.
struct AcquisitionClock {
    uint64_t session=0, ns=0;
    static bool number(std::string_view s, uint64_t& out) {
        if (s.empty()) return false;
        auto r=std::from_chars(s.data(),s.data()+s.size(),out);
        return r.ec==std::errc{} && r.ptr==s.data()+s.size() && out!=0;
    }
    bool advance(std::string_view id, double limit, double& interval) {
        interval=0;
        if (id.substr(0,4)!="acq:") return !session;
        // MotionSession has already authenticated continuity in production.
        const auto suffix=id.find(':',id.find(':',4)==id.npos ? id.size() : id.find(':',4)+1);
        if (suffix!=id.npos) {
            uint64_t window;
            if (!number(id.substr(suffix+1),window)) return false;
            id=id.substr(0,suffix);
        }
        id.remove_prefix(4);
        auto sep=id.find(':');
        uint64_t epoch, stamp;
        if (sep==id.npos || !number(id.substr(0,sep),epoch) ||
            !number(id.substr(sep+1),stamp)) return false;
        if (session) {
            if (epoch!=session || stamp<=ns) return false;
            interval=(stamp-ns)*1e-9;
            if (interval>limit) return false;
        }
        session=epoch;
        ns=stamp;
        return true;
    }
};
}
