// Plot one trot cycle in body-relative coordinates [mm].
// Build: make gait-plot (from software/)
// Run: ./tools/gait_plot [output.svg]
#include <cstdio>

#include "../gait.hpp"

namespace {

constexpr double kHipX[] = {45.0, 45.0, -45.0, -45.0};
constexpr double kHipY[] = {36.0, -36.0, 36.0, -36.0};
constexpr const char* kLegColor[] = {"#9f1239", "#075985", "#047857", "#92400e"};
constexpr int kSamples = 400;

void plot(FILE* svg, const quadruped::GaitConfig& cfg) {
    // Both panels use 4 pixels/mm, with positive x pointing right.
    constexpr double scale = 4.0;
    constexpr double center_x = 320.0;
    constexpr double center_y = 230.0;
    constexpr double ground_y = 550.0;

    std::fprintf(svg, R"SVG(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 610" role="img" aria-labelledby="title">
<title id="title">Trot foot trajectories and support polygons</title>
<rect width="640" height="610" fill="white"/>
<g font-family="sans-serif" fill="#172033">
<text x="32" y="32" font-size="22" font-weight="bold">Top view · x–y</text>
<text x="32" y="58" font-size="14">Body-relative foot tracks · duty %.2f · +x forward, +y left</text>
)SVG", cfg.duty);

    // At duty 0.60, all four feet are in stance in [0, 0.10) and [0.50, 0.60).
    constexpr double phases[] = {0.00, 0.08, 0.50, 0.58};
    constexpr const char* colors[] = {"#9333ea", "#2563eb", "#ea580c", "#0f766e"};
    // The hips are 90 mm apart in x, so the 36 mm tracks preserve the
    // front-to-rear order on both sides. Traverse around the perimeter.
    constexpr quadruped::Leg perimeter[] = {
        quadruped::Leg::FL, quadruped::Leg::RL,
        quadruped::Leg::RR, quadruped::Leg::FR
    };
    for (int i = 0; i < 4; ++i) {
        std::fprintf(svg, "<polygon fill=\"%s\" fill-opacity=\"0.12\" "
                          "stroke=\"%s\" stroke-opacity=\"0.65\" points=\"",
                     colors[i], colors[i]);
        for (auto leg : perimeter) {
            const int j = static_cast<int>(leg);
            const auto foot = quadruped::foot_position(
                phases[i] + cfg.phase_offset[j], leg, cfg);
            std::fprintf(svg, " %.3f,%.3f", center_x + scale * (kHipX[j] + foot.first),
                         center_y - scale * kHipY[j]);
        }
        std::fprintf(svg, "\"><title>Support at phase %.2f</title></polygon>\n", phases[i]);
        std::fprintf(svg, "<text x=\"%d\" y=\"409\" fill=\"%s\" font-size=\"14\">"
                          "Phase %.2f</text>\n", 54 + 145 * i, colors[i], phases[i]);
    }

    for (int j = 0; j < quadruped::kLegCount; ++j) {
        const auto leg = static_cast<quadruped::Leg>(j);
        const double y = center_y - scale * kHipY[j];
        std::fprintf(svg, "<polyline fill=\"none\" stroke=\"%s\" stroke-width=\"3\" points=\"",
                     kLegColor[j]);
        for (int s = 0; s <= kSamples; ++s) {
            const double phase = static_cast<double>(s) / kSamples + cfg.phase_offset[j];
            const auto foot = quadruped::foot_position(phase, leg, cfg);
            std::fprintf(svg, " %.3f,%.3f", center_x + scale * (kHipX[j] + foot.first), y);
        }
        std::fprintf(svg, "\"/>\n<text x=\"%.3f\" y=\"%.3f\" fill=\"%s\">%s</text>\n",
                     center_x + scale * kHipX[j] - 10, y + (kHipY[j] > 0 ? -9 : 20),
                     kLegColor[j], quadruped::leg_name(leg));
    }

    std::fprintf(svg, R"SVG(<circle cx="%.3f" cy="%.3f" r="4"/>
<text x="%.3f" y="%.3f" font-size="14">Body centre</text>
<path d="M32 427H608" stroke="#cbd5e1"/>
<text x="32" y="460" font-size="22" font-weight="bold">Side view · x–z</text>
<text x="32" y="483" font-size="14">FL · %.0f mm stride · %.0f mm step height</text>
<path d="M32 %.3fH608" stroke="#64748b" stroke-dasharray="5 4"/>
<text x="32" y="572" font-size="14">Ground</text>
<polyline fill="none" stroke="%s" stroke-width="3" points=")SVG",
                 center_x, center_y, center_x + 10, center_y + 5,
                 cfg.stride, cfg.step_height, ground_y, kLegColor[0]);
    for (int s = 0; s <= kSamples; ++s) {
        const double phase = static_cast<double>(s) / kSamples + cfg.phase_offset[0];
        const auto [x, z] = quadruped::foot_position(phase, quadruped::Leg::FL, cfg);
        std::fprintf(svg, " %.3f,%.3f", center_x + scale * (kHipX[0] + x),
                     ground_y + scale * (z - cfg.hip_height));
    }
    std::fprintf(svg, "\"/>\n</g>\n</svg>\n");
}

}  // namespace

int main(int argc, char** argv) {
    const char* path = argc > 1 ? argv[1] : "gait.svg";
    FILE* svg = std::fopen(path, "w");
    if (!svg) {
        std::perror(path);
        return 1;
    }
    quadruped::GaitConfig cfg;
    cfg.duty = 0.60;  // Match the stability checker's stance-overlap case.
    plot(svg, cfg);
    const bool write_failed = std::ferror(svg);
    if (std::fclose(svg) != 0 || write_failed) {
        std::fprintf(stderr, "Could not write %s\n", path);
        return 1;
    }
    return 0;
}
