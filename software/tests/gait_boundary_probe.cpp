// Test fixture for tools/test_gait_boundaries.py.
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <string>

#include "../gait.hpp"

int main(int argc, char* argv[]) {
    if (argc != 4) {
        std::fprintf(stderr, "Usage: %s stride duty turn\n", argv[0]);
        return 1;
    }

    try {
        quadruped::GaitConfig cfg;
        cfg.stride = std::stod(argv[1]);
        cfg.duty = std::stod(argv[2]);
        cfg.turn = std::stod(argv[3]);
        cfg.steps_per_cycle = 400;  // Match the host sweep's phase resolution.

        const auto feet = quadruped::generate_foot_positions(cfg);
        const auto steps = static_cast<std::size_t>(cfg.steps_per_cycle);
        if (feet.size() != steps) {
            std::fprintf(stderr, "Expected %zu foot samples, got %zu\n", steps, feet.size());
            return 1;
        }
        for (std::size_t sample = 0; sample < steps; ++sample) {
            for (int j = 0; j < quadruped::kLegCount; ++j) {
                const auto [x, z] = feet[sample][j];
                const double distance = std::hypot(x, z);
                if (!std::isfinite(distance) || distance < cfg.geo.min_reach() ||
                    distance > cfg.geo.max_reach()) {
                    const auto leg = static_cast<quadruped::Leg>(j);
                    std::fprintf(stderr, "Unreachable foot target at sample %zu, %s: (%g, %g) mm\n",
                                 sample, quadruped::leg_name(leg), x, z);
                    return 1;
                }
            }
        }

        // The host generator also runs IK for each target and throws on failure.
        const auto commands = quadruped::generate_cycle(cfg);
        if (commands.size() != steps) {
            std::fprintf(stderr, "Expected %zu servo samples, got %zu\n", steps, commands.size());
            return 1;
        }
        for (std::size_t sample = 0; sample < steps; ++sample) {
            for (int channel = 0; channel < quadruped::kServoCount; ++channel) {
                if (!std::isfinite(commands[sample][channel])) {
                    std::fprintf(stderr, "Nonfinite command at sample %zu, servo column %d\n",
                                 sample, channel);
                    return 1;
                }
            }
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
