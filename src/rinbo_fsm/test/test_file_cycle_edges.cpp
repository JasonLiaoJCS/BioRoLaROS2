// Standalone offline regression. No ROS entry point or hardware dependencies.
// Build with -O2 -ffp-contract=fast to exercise fused rounding on the Orin.
#include "file_cycle.hpp"
#include <iostream>
int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const auto c = rinbo_fsm::FileCycle::load(argv[1], "offline-only");
    const double counts = rinbo_fsm::tripod::kCountsPerRevolution;
    for (int i=0; i<6; ++i) {
        const double origin = 1000.0 * i;
        const auto initial = c.sample(i, 0, c.speed, origin);
        for (int n=1; n<=1000; ++n) {
            const double t = n*c.period;
            for (double phase : {std::nextafter(t,0.), t, std::nextafter(t,t+1.)}) {
                const auto r = c.sample(i,phase,c.speed,origin);
                if (!std::isfinite(r.position) || !std::isfinite(r.velocity) ||
                    std::abs(r.position-initial.position-n*counts)>1e-5 ||
                    std::abs(r.velocity-initial.velocity)>1e-4) {
                    std::cerr << "Failed wrap " << n << " leg " << i << '\n';
                    return 1;
                }
            }
        }
    }
    std::cout << "OK 1000 wraps x 6 legs x 3 points\n";
}
