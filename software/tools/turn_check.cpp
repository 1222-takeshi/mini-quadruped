#include <algorithm>
#include <array>
#include <cstdio>
#include <limits>

#include "../gait.hpp"

namespace {

constexpr double kTreadMm = 72.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

}  // namespace

int main() {
    using quadruped::Leg;
    constexpr std::array<Leg, quadruped::kLegCount> legs{
        Leg::FL, Leg::RL, Leg::FR, Leg::RR};

    std::printf("Turning analysis with default gait settings (tread %.0f mm)\n",
                kTreadMm);
    std::puts("Turn   FL (mm)   RL (mm)   FR (mm)   RR (mm)   Yaw (deg/cycle)   Cycles/360 deg   Servo [0, 180]");

    quadruped::GaitConfig cfg;
    for (double turn : {0.0, 0.1, 0.2, 0.3, 0.4, 0.5}) {
        cfg.turn = turn;
        const auto positions = quadruped::generate_foot_positions(cfg);
        std::array<double, quadruped::kLegCount> travel{};
        for (Leg leg : legs) {
            const int index = static_cast<int>(leg);
            double min_x = positions.front()[index].first;
            double max_x = min_x;
            for (const auto& row : positions) {
                min_x = std::min(min_x, row[index].first);
                max_x = std::max(max_x, row[index].first);
            }
            travel[index] = max_x - min_x;
        }

        const double left = (travel[static_cast<int>(Leg::FL)] +
                             travel[static_cast<int>(Leg::RL)]) / 2.0;
        const double right = (travel[static_cast<int>(Leg::FR)] +
                              travel[static_cast<int>(Leg::RR)]) / 2.0;
        const double yaw = (right - left) / kTreadMm * kRadToDeg;
        const double cycles = yaw > 0.0 ? 360.0 / yaw
                                        : std::numeric_limits<double>::infinity();

        bool feasible = true;
        for (const auto& row : quadruped::generate_cycle(cfg)) {
            for (double angle : row) {
                feasible &= angle >= 0.0 && angle <= 180.0;
            }
        }

        std::printf("%4.1f", turn);
        for (Leg leg : legs) {
            std::printf("  %8.2f", travel[static_cast<int>(leg)]);
        }
        std::printf("  %16.2f  %15.2f   %s\n", yaw, cycles,
                    feasible ? "OK" : "OUT OF RANGE");
    }
}
