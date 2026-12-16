#include "../gait.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

using namespace quadruped;
using Frame = std::array<double, kServoCount>;
using Cycle = std::vector<Frame>;

// Sample the sketch's absolute millis() phase at 1 ms resolution.
constexpr int kCycleMs = 1600;
constexpr int kUpdateMs = 20;

struct Pose {
    char id;
    Cycle cycle;
};

Pose held_pose(char id, const Frame& frame) {
    return {id, Cycle(kCycleMs, frame)};
}

Frame neutral(const GaitConfig& cfg) {
    const auto [a1, a2] = inverse_kinematics(0.0, cfg.hip_height, cfg.geo, cfg.elbow_sign);
    const double degrees = 180.0 / std::acos(-1.0);
    Frame frame;
    for (int i = 0; i < kLegCount; ++i) {
        const auto [hip, knee] = to_servo_angles(static_cast<Leg>(i), a1 * degrees,
                                                a2 * degrees, cfg);
        frame[2 * i] = hip;
        frame[2 * i + 1] = knee;
    }
    return frame;
}

struct Jump {
    double degrees = -1.0;
    char before = '?';
    char after = '?';
    int old_ms = 0;
};

void report(const char* name, const std::vector<Pose>& before,
            const std::vector<Pose>& after, int step = 0) {
    std::array<Jump, kServoCount> maxima;
    for (const auto& from : before) {
        for (const auto& to : after) {
            if (from.id == to.id) continue;
            for (int ms = 0; ms < kCycleMs; ++ms) {
                const auto& old = from.cycle[ms];
                const auto& next = to.cycle[(ms + step) % kCycleMs];
                for (int j = 0; j < kServoCount; ++j) {
                    const double jump = std::abs(std::clamp(next[j], 0.0, 180.0) -
                                                 std::clamp(old[j], 0.0, 180.0));
                    if (jump > maxima[j].degrees) maxima[j] = {jump, from.id, to.id, ms};
                }
            }
        }
    }
    for (int j = 0; j < kServoCount; ++j) {
        const auto [jump, from, to, ms] = maxima[j];
        std::printf("%-7s %3s %-4s %6c %5c %9d %8d %8.3f\n", name,
                    leg_name(static_cast<Leg>(j / 2)), j % 2 ? "knee" : "hip",
                    from, to, ms, (ms + step) % kCycleMs, jump);
    }
}

void add_gait(std::vector<Pose>& gaits, const GaitConfig& cfg) {
    const char id = static_cast<char>('0' + gaits.size());
    std::printf("config %c %5.1f %.2f %+.2f\n", id, cfg.stride, cfg.duty, cfg.turn);
    gaits.push_back({id, generate_cycle(cfg)});
}

}  // namespace

int main() {
    GaitConfig cfg;
    cfg.steps_per_cycle = kCycleMs;
    std::printf("Gait command transitions (CYCLE_MS=%d, UPDATE_MS=%d, grid=1 ms)\n",
                kCycleMs, kUpdateMs);
    std::vector<Pose> gaits;
    add_gait(gaits, cfg);
    for (double stride : {10.0, 60.0}) {
        for (double duty : {0.4, 0.75}) {
            for (double turn : {-0.6, 0.6}) {
                cfg.stride = stride;
                cfg.duty = duty;
                cfg.turn = turn;
                add_gait(gaits, cfg);
            }
        }
    }

    Frame center;
    center.fill(cfg.servo_center);
    const std::vector<Pose> n{held_pose('n', neutral(cfg))};
    const std::vector<Pose> c{held_pose('c', center)};
    std::puts("Case    Leg Joint Before After Before_ms After_ms Jump(deg)");
    report("n->g", n, gaits);
    report("c->g", c, gaits);
    report("g->n", gaits, n);
    report("g->c", gaits, c);
    // g off issues no write, so the held command has zero jump at any phase.
    for (int j = 0; j < kServoCount; ++j) {
        std::printf("g-off   %3s %-4s      0     0         0        0    0.000\n",
                    leg_name(static_cast<Leg>(j / 2)), j % 2 ? "knee" : "hip");
    }
    report("u-same", gaits, gaits);
    report("u-next", gaits, gaits, kUpdateMs);
}
