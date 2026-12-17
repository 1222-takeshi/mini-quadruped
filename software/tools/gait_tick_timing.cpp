// Host-only operation-count and wall-time probe for one sketch gait tick.
// Builds the actual Nano sketch against tests/nano_stubs, so the calls counted
// are the sketch's leg/IK math calls. Host elapsed time is not Nano/AVR timing
// and this tool defines no pass criteria.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {

struct MathCounts {
    long long sqrt, floor, sin, cos, acos, atan2;
};

MathCounts calls{};

double counted_sqrt(double x) { ++calls.sqrt; return std::sqrt(x); }
double counted_floor(double x) { ++calls.floor; return std::floor(x); }
double counted_sin(double x) { ++calls.sin; return std::sin(x); }
double counted_cos(double x) { ++calls.cos; return std::cos(x); }
double counted_acos(double x) { ++calls.acos; return std::acos(x); }
double counted_atan2(double y, double x) { ++calls.atan2; return std::atan2(y, x); }

}  // namespace

#define sqrt counted_sqrt
#define floor counted_floor
#define sin counted_sin
#define cos counted_cos
#define acos counted_acos
#define atan2 counted_atan2
#include "../firmware/quadruped_nano/quadruped_nano.ino"
#undef sqrt
#undef floor
#undef sin
#undef cos
#undef acos
#undef atan2

namespace {

struct Totals {
    MathCounts math{};
    long long pwm = 0;
    double ns = 0.0;
    int ticks = 0;
};

void command(const char* line) {
    Serial.input = std::string(line) + "\n";
    loop();
    Serial.output.clear();
}

void measure_tick(Totals& total, double& tick_ns) {
    clockMs += UPDATE_MS;
    calls = {};
    pwmWrites.clear();
    const auto start = std::chrono::steady_clock::now();
    loop();
    const auto end = std::chrono::steady_clock::now();
    if (pwmWrites.size() != 8) {
        std::fprintf(stderr, "expected one 8-servo gait tick\n");
        std::exit(1);
    }
    tick_ns = std::chrono::duration<double, std::nano>(end - start).count();
    total.math.sqrt += calls.sqrt;
    total.math.floor += calls.floor;
    total.math.sin += calls.sin;
    total.math.cos += calls.cos;
    total.math.acos += calls.acos;
    total.math.atan2 += calls.atan2;
    total.pwm += static_cast<long long>(pwmWrites.size());
    total.ns += tick_ns;
    ++total.ticks;
}

void report(const char* mode, const Totals& t) {
    const long long total_calls = t.math.sqrt + t.math.floor + t.math.sin +
                                  t.math.cos + t.math.acos + t.math.atan2;
    std::printf("%-10s %5d %4lld %5lld %3lld %3lld %4lld %5lld %5lld %3lld %9.0f\n",
                mode, t.ticks, t.math.sqrt / t.ticks, t.math.floor / t.ticks,
                t.math.sin / t.ticks, t.math.cos / t.ticks,
                t.math.acos / t.ticks, t.math.atan2 / t.ticks,
                total_calls / t.ticks, t.pwm / t.ticks, t.ns / t.ticks);
}

}  // namespace

int main() {
    constexpr int kSteadyCycles = 20;
    constexpr int kBlendCycles = 20;
    const int blend_ticks = static_cast<int>(BLEND_MS / UPDATE_MS);
    const int steady_ticks = 1600 / static_cast<int>(UPDATE_MS) * kSteadyCycles;

    setup();
    pwmWrites.clear();
    Serial.output.clear();
    command("g");
    clockMs = 520;
    loop();  // Start the blend clock at weight 0.
    clockMs = 1040;
    loop();  // Finish the initial blend and reach steady state.
    pwmWrites.clear();

    Totals steady, pose_blend, gait_blend;
    double discard = 0.0;
    for (int i = 0; i < steady_ticks; ++i) measure_tick(steady, discard);

    for (int i = 0; i < kBlendCycles; ++i) {
        command("g");
        command("g");
        for (int k = 0; k < blend_ticks; ++k) measure_tick(pose_blend, discard);
        clockMs += UPDATE_MS;
        loop();  // Complete the blend untimed.
        pwmWrites.clear();
    }

    bool wide = true;
    for (int i = 0; i < kBlendCycles; ++i) {
        command(wide ? "u 60 0.5 0.6" : "u 36 0.5 0");
        wide = !wide;
        for (int k = 0; k < blend_ticks; ++k) measure_tick(gait_blend, discard);
        clockMs += UPDATE_MS;
        loop();  // Complete the blend untimed.
        pwmWrites.clear();
    }

    std::printf("Gait tick host probe (CYCLE_MS=%lu, UPDATE_MS=%lu, BLEND_MS=%lu)\n",
                CYCLE_MS, UPDATE_MS, BLEND_MS);
    std::puts("Host-only math-call counts per tick and averaged loop() wall time.");
    std::puts("Not Nano/AVR timing; no pass criteria are defined by these figures.");
    std::puts("Mode       Ticks sqrt floor sin cos acos atan2 Calls PWM Host_ns");
    report("steady", steady);
    report("pose-blend", pose_blend);
    report("gait-blend", gait_blend);
}
