#include "../gait.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

// Nano sketch timing and documented u limits, checked by the host test.
constexpr int kCycleMs = 1600;
constexpr int kUpdateMs = 20;
constexpr double kUpdateSeconds = kUpdateMs / 1000.0;
static_assert(kCycleMs % kUpdateMs == 0, "Expected full updates per cycle");
constexpr int kSamples = kCycleMs / kUpdateMs;

void report(const char* label, const quadruped::GaitConfig& cfg) {
    const auto cycle = quadruped::generate_cycle(cfg);
    for (int joint = 0; joint < quadruped::kServoCount; ++joint) {
        double min_angle = cycle.front()[joint];
        double max_angle = min_angle;
        double max_step = 0.0;
        double previous = cycle.back()[joint];  // Include the cycle wrap.
        for (const auto& row : cycle) {
            const double angle = row[joint];
            min_angle = std::min(min_angle, angle);
            max_angle = std::max(max_angle, angle);
            max_step = std::max(max_step, std::abs(angle - previous));
            previous = angle;
        }
        const auto leg = static_cast<quadruped::Leg>(joint / 2);
        std::printf("%-7s %10.2f %5.2f %5.2f  %3s %-4s %9.3f %9.3f %12.3f %14.3f\n",
                    label, cfg.stride, cfg.duty, cfg.turn,
                    quadruped::leg_name(leg), joint % 2 == 0 ? "hip" : "knee",
                    min_angle, max_angle, max_step, max_step / kUpdateSeconds);
    }
}

}  // namespace

int main() {
    quadruped::GaitConfig cfg;
    cfg.steps_per_cycle = kSamples;

    std::printf("Nominal gait command analysis (CYCLE_MS=%d, UPDATE_MS=%d, samples=%d)\n",
                kCycleMs, kUpdateMs, cfg.steps_per_cycle);
    std::puts("Case    Stride(mm)  Duty  Turn  Leg Joint  Min(deg)  Max(deg) "
              "MaxStep(deg) MaxRate(deg/s)");
    report("default", cfg);

    for (double stride : {10.0, 60.0}) {
        for (double duty : {0.4, 0.75}) {
            for (double turn : {-0.6, 0.6}) {
                cfg.stride = stride;
                cfg.duty = duty;
                cfg.turn = turn;
                report("corner", cfg);
            }
        }
    }
}
