// Offline only. Feed columns extracted from controller_samples.csv. No ROS.
// Report the first crossing per excursion, then keep observing recorded data.
#include "reverse_feedback.hpp"
#include <array>
#include <iostream>
#include <iomanip>
#include <limits>

int main() {
    using rinbo_fsm::tripod::ReverseFeedback;
    std::array<ReverseFeedback,6> watches{};
    uint64_t ns=0, seq=0;
    double ratio=0;
    std::cout<<std::setprecision(12);
    while (std::cin>>ns>>seq>>ratio) {
        for (int i=0; i<6; ++i) {
            double x, goal, v, u;
            if (!(std::cin>>x>>goal>>v>>u)) return 2;
            auto& g=watches[i];
            if (g.update(ns,x,goal,v,u)) {
                std::cout<<i<<" "<<g.peak_ns<<" "<<ns<<" "<<seq<<" "<<ratio<<" "
                         <<g.peak-x<<" "<<goal-g.peak_goal<<" "<<u<<"\n";
            }
        }
    }
    return std::cin.eof()?0:1;
}
