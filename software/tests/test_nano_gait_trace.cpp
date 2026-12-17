// Run the actual sketch with an injected clock, serial input and recorded PWM writes.
#include <algorithm>
#include <array>
#undef NDEBUG  // Keep trace assertions active for release builds.
#include <cassert>

#include "../firmware/quadruped_nano/quadruped_nano.ino"
#include "../gait.hpp"

using Angles = std::array<double, 8>;
using Frame = std::array<int, 8>;
using quadruped::GaitConfig;

// phaseShiftMs: extra phase from millis() wraps (each wrap adds 2^32 % 1600 = 896 ms).
Angles gaitAt(uint32_t ms, const GaitConfig& params, uint32_t phaseShiftMs = 0) {
    Angles angles;
    const double phase = ((uint64_t{ms} + phaseShiftMs) % 1600) / 1600.0;
    for (int i = 0; i < 4; ++i) {
        const auto leg = static_cast<quadruped::Leg>(i);
        const auto [hip, knee] = leg_joint_angles(phase + params.phase_offset[i], leg, params);
        const auto [hipCmd, kneeCmd] = to_servo_angles(leg, hip, knee, params);
        angles[2 * i] = std::clamp(hipCmd, 0.0, 180.0);
        angles[2 * i + 1] = std::clamp(kneeCmd, 0.0, 180.0);
    }
    return angles;
}

Frame takeFrame() {
    Frame frame;
    assert(pwmWrites.size() == frame.size());
    for (int ch = 0; ch < 8; ++ch) {
        assert(pwmWrites[ch].first == ch);
        frame[ch] = pwmWrites[ch].second;
    }
    pwmWrites.clear();
    return frame;
}

void expectFrame(const Angles& from, const Angles& to, double weight) {
    const Frame actual = takeFrame();
    for (int ch = 0; ch < 8; ++ch) {
        const double angle = from[ch] + (to[ch] - from[ch]) * weight;
        const int expected = (500 + 2000 * angle / 180) * 4096 * 50 / 1000000;
        // The independent host gait uses double precision throughout.
        assert(std::abs(actual[ch] - expected) <= 1);
    }
}

void tick(uint32_t ms) {
    clockMs = ms;
    loop();
}

void command(const std::string& line, const std::string& reply) {
    Serial.input = line + "\n";
    loop();
    assert(Serial.output == reply + "\r\n");
    Serial.output.clear();
}

int main() {
    const GaitConfig defaults;
    GaitConfig wide = defaults;
    wide.stride = 60;
    wide.duty = 0.4;
    wide.turn = -0.6;
    GaitConfig latest = defaults;
    latest.stride = 40;
    latest.duty = 0.55;
    latest.turn = 0.2;

    setup();
    const Frame neutral = takeFrame();
    Serial.output.clear();
    command("g", "gait on");
    assert(pwmWrites.empty());
    tick(117);
    assert(takeFrame() == neutral);
    tick(617);
    expectFrame({}, gaitAt(617, defaults), 1);

    command("u 60 0.4 -0.6", "ok");
    command("u 20 0.7 0.3", "ok");
    command("u 40 0.55 0.2", "ok");
    command("u 60 0.4 0" + std::string(32, ' '),
            "usage: u <stride 10-60> <duty 0.4-0.75> <turn -0.6..0.6>");
    tick(637);
    expectFrame({}, gaitAt(637, defaults), 1);
    tick(762);
    expectFrame(gaitAt(762, defaults), gaitAt(762, wide), 0.15625);
    tick(1141);
    expectFrame({}, gaitAt(1141, wide), 1);
    tick(1161);
    expectFrame({}, gaitAt(1161, wide), 1);
    tick(1411);
    expectFrame(gaitAt(1411, wide), gaitAt(1411, latest), 0.5);

    command("u 36 0.5 0", "ok");
    tick(1431);
    const Frame held = takeFrame();
    command("g", "gait off");
    tick(2000);
    command("g", "gait on");
    assert(takeFrame() == held);
    tick(2500);
    expectFrame({}, gaitAt(2500, defaults), 1);

    command("u 60 0.4 -0.6", "ok");
    command("u 40 0.55 0.2", "ok");
    command("c", "center");
    Frame manual = takeFrame();
    command("g", "gait on");
    command("s 3 200", "set");
    assert(pwmWrites.size() == 1 && pwmWrites.front().first == 3);
    assert(pwmWrites.front().second == 512);
    manual[3] = 512;
    pwmWrites.clear();
    tick(2600);
    assert(pwmWrites.empty());

    clockMs = UINT32_MAX - 99;
    command("g", "gait on");
    assert(takeFrame() == manual);
    tick(150);  // 250 ms after the first blended tick.
    Angles manualAngles;
    manualAngles.fill(90);
    manualAngles[3] = 180;
    expectFrame(manualAngles, gaitAt(150, latest, 896), 0.5);
    tick(400);
    expectFrame({}, gaitAt(400, latest, 896), 1);

    // Phase must be continuous across the wrap: 20 ms steps stay 20 ms apart.
    {
        clockMs = UINT32_MAX - 40;
        tick(clockMs);
        pwmWrites.clear();
        uint32_t t = UINT32_MAX - 20;
        for (int i = 0; i < 4; ++i, t += 20) {  // t wraps to 0 on the way
            tick(t);
            const uint32_t wrapped = t < 400 ? 1792 : 896;  // second wrap in this trace
            expectFrame({}, gaitAt(t, latest, wrapped), 1);
        }
    }

    command("u 60 0.4 -0.6", "ok");
    command("n", "neutral");
    assert(takeFrame() == neutral);
    tick(1000);
    assert(pwmWrites.empty());
}
