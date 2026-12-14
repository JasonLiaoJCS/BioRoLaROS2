#pragma once
#include "tripod_reference.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <vector>
#include <string>
#include <stdexcept>

namespace rinbo_fsm {
struct FileCycle {
    using Row = std::array<double,13>;
    std::vector<Row> rows;
    std::array<double,6> standing{}, scales{};
    double period=0, speed=0;

    static FileCycle load(const std::string& path,const std::string& hash) {
        const auto cfg=YAML::LoadFile(path);
        FileCycle c;
        c.period=cfg["period"].as<double>();
        c.speed=cfg["speed"].as<double>();
        if (cfg["reference"].as<std::string>("measured-cad") == "tripod-standing") {
            // origin is already the live Standing encoder in Tripod coordinates.
            // position() applied the right-side sign before we got here.
            c.standing.fill(0.0);
            c.scales.fill(tripod::kCountsPerRevolution / (2.0 * M_PI));
        } else {
            if (cfg["reference"].as<std::string>("measured-cad") != "measured-cad")
                throw std::runtime_error("Unknown file cycle reference");
            c.standing=cfg["standing"].as<std::array<double,6>>();
            c.scales=cfg["scales"].as<std::array<double,6>>();
            for (double& scale : c.scales) {
                if (!std::isfinite(scale) || scale == 0) throw std::runtime_error("Invalid CAD direction");
                scale = std::copysign(tripod::kCountsPerRevolution / (2*M_PI), scale);
            }
        }
        c.rows=cfg["rows"].as<std::vector<Row>>();
        if(cfg["site_hash"].as<std::string>()!=hash || c.rows.size()!=473 ||
           !(c.speed>0 && c.speed<=1) || !(c.period>0 && c.period<1) || c.rows.front()[0]!=0)
            throw std::runtime_error("Invalid mixed606 cycle or site calibration");
        double last=-1;
        for(const auto& r:c.rows) {
            if(!std::all_of(r.begin(),r.end(),[](double x){return std::isfinite(x);}) ||
               r[0]<=last || r[0]>=c.period) throw std::runtime_error("Invalid mixed606 sample");
            last=r[0];
        }
        for(unsigned i=0;i<6;i++) if(!std::isfinite(c.standing[i]) || !std::isfinite(c.scales[i]) || c.scales[i]==0)
            throw std::runtime_error("Invalid model-to-encoder alignment");
        return c;
    }
    double alignment(unsigned i) const {
        return std::remainder(rows.front()[1+i]-standing[i],2*M_PI)*scales[i];
    }
    tripod::Reference sample(unsigned i,double phase,double rate,double origin) const {
        const double turns=std::floor(phase/period);
        // At an exact wrap a fused multiply-subtract can leave a tiny
        // negative residual. Avoid interpolating row zero against itself.
        const double residual=phase-turns*period;
        const double t=residual<0.0 ? 0.0 : residual;
        auto next=std::upper_bound(rows.begin(),rows.end(),t,[](double x,const Row& row){return x<row[0];});
        const auto& a=next==rows.begin()?rows.front():*(next-1);
        const bool wrap=next==rows.end();
        const auto& b=wrap?rows.front():*next;
        const double u=(t-a[0])/((wrap?period:b[0])-a[0]);
        const double pos=a[1+i]+u*(b[1+i]+(wrap?2*M_PI:0)-a[1+i]);
        const double vel=a[7+i]+u*(b[7+i]-a[7+i]);
        return {origin+alignment(i)+(turns*2*M_PI+pos-rows.front()[1+i])*scales[i],vel*rate*scales[i]};
    }
};
}
