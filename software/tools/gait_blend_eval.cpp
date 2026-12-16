// Host-only evaluation of a few explicit command blends for neutral->gait and
// mid-walk parameter changes. Reuses the gait/IK model of
// gait_transition_jumps.cpp (1600 ms cycle, 20 ms update, 1 ms start grid,
// 0-180 deg clamp). Prototype only: it models no firmware behavior.
#include "../gait.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using namespace quadruped;
using Frame = std::array<double, kServoCount>;
using Cycle = std::vector<Frame>;

constexpr int kCycleMs = 1600;
constexpr int kUpdateMs = 20;

enum class Shape { Step, Linear, Smoothstep };

const char* shape_name(Shape s) {
    return s == Shape::Step ? "step" : s == Shape::Linear ? "linear" : "smooth";
}

// Blend weight for progress s in [0, 1].
double weight(Shape shape, double s) {
    if (shape == Shape::Step) return 1.0;
    return shape == Shape::Linear ? s : s * s * (3.0 - 2.0 * s);
}

struct Variant {
    Shape shape;
    int duration_ms;
};

struct Source {
    std::string id;
    Cycle cycle;  // length kCycleMs; a held pose repeats one frame
};

Frame clamped(Frame f) {
    for (double& v : f) v = std::clamp(v, 0.0, 180.0);
    return f;
}

Frame neutral(const GaitConfig& cfg) {
    const auto [a1, a2] = inverse_kinematics(0.0, cfg.hip_height, cfg.geo, cfg.elbow_sign);
    const double deg = 180.0 / std::acos(-1.0);
    Frame f;
    for (int i = 0; i < kLegCount; ++i) {
        const auto [hip, knee] = to_servo_angles(static_cast<Leg>(i), a1 * deg, a2 * deg, cfg);
        f[2 * i] = hip;
        f[2 * i + 1] = knee;
    }
    return f;
}

Source gait(const char* id, double stride, double duty, double turn) {
    GaitConfig cfg;
    cfg.steps_per_cycle = kCycleMs;
    cfg.stride = stride;
    cfg.duty = duty;
    cfg.turn = turn;
    return {id, generate_cycle(cfg)};
}

// Held pose with one servo overridden, as the sketch's `s <ch> <deg>` writes it.
Source servo_pose(const char* id, const Frame& base, int channel, double deg) {
    Frame f = base;
    f[channel] = deg;
    return {id, Cycle(kCycleMs, f)};
}

const Frame& at(const Source& s, int ms) {
    return s.cycle[((ms % kCycleMs) + kCycleMs) % kCycleMs];
}

double max_diff(const Frame& a, const Frame& b, int* joint = nullptr) {
    double best = -1.0;
    for (int j = 0; j < kServoCount; ++j) {
        const double a_joint = std::clamp(a[j], 0.0, 180.0);
        const double b_joint = std::clamp(b[j], 0.0, 180.0);
        const double d = std::abs(a_joint - b_joint);
        if (d > best) {
            best = d;
            if (joint) *joint = j;
        }
    }
    return best;
}

std::string joint_name(int j) {
    return std::string(leg_name(static_cast<Leg>(j / 2))) + (j % 2 ? ".knee" : ".hip");
}

// Command at tick k after a transition begun at t0 (ms).
Frame command(const Source& from, const Source& to, int t0, int k, const Variant& v) {
    const int t = t0 + k * kUpdateMs;
    const double s = v.duration_ms > 0 ? std::min(1.0, double(k * kUpdateMs) / v.duration_ms) : 1.0;
    const double w = weight(v.shape, s);
    const Frame a = clamped(at(from, t)), b = clamped(at(to, t));
    Frame out;
    for (int j = 0; j < kServoCount; ++j) out[j] = (1.0 - w) * a[j] + w * b[j];
    return out;
}

void evaluate(const char* name, const Source& from, const Source& to, const Variant& v) {
    const int ticks = (v.duration_ms + kUpdateMs - 1) / kUpdateMs;  // first tick with w == 1
    double worst = -1.0, start_gap = 0.0, end_gap = 0.0;
    int worst_joint = 0, worst_ms = 0;
    for (int t0 = 0; t0 < kCycleMs; ++t0) {
        Frame prev = clamped(at(from, t0 - kUpdateMs));
        for (int k = 0; k <= ticks + 1; ++k) {
            const Frame c = command(from, to, t0, k, v);
            int j = 0;
            const double step = max_diff(c, prev, &j);
            if (step > worst) worst = step, worst_joint = j, worst_ms = t0;
            prev = c;
        }
        start_gap = std::max(start_gap, max_diff(command(from, to, t0, 0, v), at(from, t0)));
        end_gap = std::max(end_gap, max_diff(command(from, to, t0, ticks, v),
                                             at(to, t0 + ticks * kUpdateMs)));
    }
    std::printf("row %-5s %-6s %5d %-8s %5d %8.3f %8.3f %8.3f\n", name, shape_name(v.shape),
                v.duration_ms, joint_name(worst_joint).c_str(), worst_ms, worst, start_gap,
                end_gap);
}

// Largest one-update change of an unblended gait, as a reference scale.
void reference(const Source& g) {
    double worst = -1.0;
    int joint = 0;
    for (int t = 0; t < kCycleMs; ++t) {
        int j = 0;
        const double d = max_diff(at(g, t + kUpdateMs), at(g, t), &j);
        if (d > worst) worst = d, joint = j;
    }
    std::printf("ref %-5s %-8s %8.3f\n", g.id.c_str(), joint_name(joint).c_str(), worst);
}

}  // namespace

int main() {
    GaitConfig cfg;
    const Source d = gait("d", cfg.stride, cfg.duty, cfg.turn);
    const Source l = gait("L", 60.0, 0.4, 0.6);
    const Source s = gait("S", 10.0, 0.75, -0.6);
    const Source n{"n", Cycle(kCycleMs, neutral(cfg))};

    std::printf("Gait blend evaluation (CYCLE_MS=%d, UPDATE_MS=%d, grid=1 ms)\n", kCycleMs,
                kUpdateMs);
    // Held poses reachable from the serial commands: `c` (all raw 90), `s 1 <deg>`
    // on top of neutral, and the frame a stopped gait (`g` off) leaves in place.
    const Source ctr{"c", Cycle(kCycleMs, Frame{90, 90, 90, 90, 90, 90, 90, 90})};
    const Source s0 = servo_pose("s0", n.cycle[0], 1, 0.0);
    const Source s180 = servo_pose("s180", n.cycle[0], 1, 180.0);
    const Source h0{"h0", Cycle(kCycleMs, clamped(at(d, 0)))};
    const Source h800{"h800", Cycle(kCycleMs, clamped(at(d, 800)))};

    std::puts("cfg d default, L stride 60 duty 0.40 turn +0.60, S stride 10 duty 0.75 turn -0.60");
    std::puts("ref  Cfg   Joint    Step(deg)");
    for (const Source* g : {&d, &l, &s}) reference(*g);
    std::puts("row  Case  Shape  Dur_ms Joint    Start_ms  MaxStep StartGap   EndGap");
    const std::vector<Variant> variants = {
        {Shape::Step, 0},      {Shape::Linear, 200},  {Shape::Linear, 500},
        {Shape::Linear, 1000}, {Shape::Smoothstep, 200}, {Shape::Smoothstep, 500},
        {Shape::Smoothstep, 1000}};
    struct Case {
        const char* name;
        const Source *from, *to;
    };
    for (const Case& c : {Case{"n>d", &n, &d}, Case{"n>L", &n, &l}, Case{"d>L", &d, &l},
                          Case{"L>d", &l, &d}, Case{"d>S", &d, &s}}) {
        for (const Variant& v : variants) evaluate(c.name, *c.from, *c.to, v);
    }
    // Held-pose starts other than neutral. Appended after the rows above.
    std::puts("held c all raw 90; s0/s180 neutral with ch1 set to 0/180 deg; h0/h800 gait d frame at 0/800 ms");
    for (const Source* h : {&ctr, &s0, &s180, &h0, &h800}) {
        for (const Source* t : {&d, &l}) {
            const std::string name = h->id + ">" + t->id;
            for (const Variant& v : variants) evaluate(name.c_str(), *h, *t, v);
        }
    }
}
