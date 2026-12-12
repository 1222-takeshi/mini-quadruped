#!/usr/bin/env python3
"""Quasi-static joint torque profile for the large quadruped (issue #74).

Desk feasibility only. Reproduces the static torque table of
docs/LARGE_QUADRUPED.md section 3, then derives peak, standing-hold,
stance-RMS and whole-cycle-RMS torque for hip abduction, hip pitch and
knee pitch from the repository geometry (L1 180, L2 200, hip height 300,
stride 120, abduction lateral lever 80 mm).

Model (see docs/LARGE_CONTINUOUS_TORQUE.md for the assumptions):
  * vertical ground force only; leg mass, friction, impacts neglected;
  * trot, diagonal pairs in phase, the two pairs half a cycle apart;
  * the foot moves linearly from +stride/2 to -stride/2 (fore to aft of
    the hip-pitch axis) during stance; swing torque is taken as zero;
  * load sharing "equal": body weight split equally among the legs on
    the ground (4 legs during overlap when duty > 0.5);
    load sharing "conservative": every stance leg carries mg/2 for the
    whole stance, as if the other pair never took any load.

The x2 sizing margin is NOT applied to anything except the "x2" column.

From the repository root:
    python3 tools/large_torque_profile.py          # print tables
    python3 tools/large_torque_profile.py --check  # tables + self-checks
"""

import math
import sys

L1 = 180.0          # mm, upper link
L2 = 200.0          # mm, lower link
HIP_H = 300.0       # mm, hip-pitch axis height
STRIDE = 120.0      # mm, foot travel in stance (+-60 about the hip axis)
ABD_LEVER = 80.0    # mm, lateral foot offset from the abduction axis
MARGIN = 2.0        # sizing margin factor assumed in LARGE_QUADRUPED.md
DUTIES = (0.50, 0.60, 0.65)
MASSES_KG = (7.0, 9.0)
JOINTS = ("abduction", "hip_pitch", "knee_pitch")
N_PHASE = 20000     # midpoint samples per gait cycle
KGFCM_TO_NM = 0.0980665


def knee_x(foot_x, l1=L1, l2=L2, h=HIP_H):
    """Knee x relative to the hip axis; knee points backward (smaller x)."""
    d = math.hypot(foot_x, h)
    if d > l1 + l2 or d < abs(l1 - l2):
        raise ValueError("foot out of reach")
    a = (l1 ** 2 - l2 ** 2 + d ** 2) / (2 * d)   # along hip->foot line
    p = math.sqrt(max(l1 ** 2 - a ** 2, 0.0))    # perpendicular offset
    ux, uy = foot_x / d, -h / d
    # Two candidates: a*u +- p*perp(u); pick the one with the smaller x.
    cands = [a * ux - s * p * uy for s in (1.0, -1.0)]
    return min(cands)


def joint_torques(force_kgf, foot_x):
    """Magnitude of joint torque in kg-cm for a vertical foot force."""
    lever_hip = abs(foot_x) / 10.0
    lever_knee = abs(foot_x - knee_x(foot_x)) / 10.0
    lever_abd = ABD_LEVER / 10.0
    return {
        "abduction": force_kgf * lever_abd,
        "hip_pitch": force_kgf * lever_hip,
        "knee_pitch": force_kgf * lever_knee,
    }


def stance_foot_x(s):
    """Foot x for stance progress s in [0, 1]: +stride/2 -> -stride/2."""
    return STRIDE / 2.0 - STRIDE * s


def contacts(u, duty):
    """Legs on the ground at the phase u of one diagonal pair."""
    other = (u + 0.5) % 1.0
    return 2 + (2 if other < duty else 0)


def profile(mass_kg, duty, sharing="equal"):
    """Peak / stance RMS / whole-cycle RMS per joint, kg-cm.

    Returns dict joint -> (peak, stance_rms, cycle_rms).
    """
    peak = dict.fromkeys(JOINTS, 0.0)
    sq_sum = dict.fromkeys(JOINTS, 0.0)
    n_stance = 0
    for i in range(N_PHASE):
        u = (i + 0.5) / N_PHASE
        if u >= duty:
            continue                       # swing: torque taken as zero
        n_stance += 1
        if sharing == "equal":
            f = mass_kg / contacts(u, duty)
        elif sharing == "conservative":
            f = mass_kg / 2.0
        else:
            raise ValueError(sharing)
        t = joint_torques(f, stance_foot_x(u / duty))
        for j in JOINTS:
            peak[j] = max(peak[j], t[j])
            sq_sum[j] += t[j] ** 2
    out = {}
    for j in JOINTS:
        stance_rms = math.sqrt(sq_sum[j] / n_stance)
        cycle_rms = math.sqrt(sq_sum[j] / N_PHASE)
        out[j] = (peak[j], stance_rms, cycle_rms)
    return out


def standing_hold(mass_kg, foot_x=0.0):
    """Four legs on the ground, mass shared equally, foot at foot_x."""
    return joint_torques(mass_kg / 4.0, foot_x)


def static_table(mass_kg):
    """Doc table: F = m/2, hip foot offset 60 mm, knee at foot +60 mm."""
    f = mass_kg / 2.0
    t = joint_torques(f, STRIDE / 2.0)
    return t


def fmt_row(cells, widths):
    return "| " + " | ".join(str(c).rjust(w) for c, w in zip(cells, widths)) + " |"


def print_static():
    print("== Static table check (F = m/2, foot +60 mm, vertical force) ==")
    head = ["m kg", "joint", "static kg-cm", "x2 kg-cm", "static N*m"]
    w = [5, 11, 12, 9, 10]
    print(fmt_row(head, w))
    for m in MASSES_KG:
        t = static_table(m)
        for j in JOINTS:
            print(fmt_row([m, j, "%.1f" % t[j], "%.1f" % (MARGIN * t[j]),
                           "%.2f" % (t[j] * KGFCM_TO_NM)], w))
    print()
    print("Knee lever arm vs foot x (IK, h=300):")
    for x in (-60.0, 0.0, 60.0):
        print("  foot %+4.0f mm  knee x %+7.1f mm  lever %5.1f mm"
              % (x, knee_x(x), x - knee_x(x)))
    print()


def print_profiles():
    for sharing in ("equal", "conservative"):
        print("== Trot profile, sharing = %s (kg-cm; N*m in brackets) ==" % sharing)
        head = ["m kg", "duty", "joint", "peak", "hold(x=0)", "stance RMS",
                "cycle RMS"]
        w = [5, 5, 11, 15, 15, 15, 15]
        print(fmt_row(head, w))
        for m in MASSES_KG:
            hold = standing_hold(m)
            for d in DUTIES:
                p = profile(m, d, sharing)
                for j in JOINTS:
                    pk, sr, cr = p[j]
                    cells = [m, "%.2f" % d, j]
                    for v in (pk, hold[j], sr, cr):
                        cells.append("%.1f (%.2f)" % (v, v * KGFCM_TO_NM))
                    print(fmt_row(cells, w))
        print()
    print("== Standing hold, 4 legs, F = m/4, by foot x (kg-cm) ==")
    w = [5, 9, 11, 9, 9]
    print(fmt_row(["m kg", "foot x mm", "abduction", "hip", "knee"], w))
    for m in MASSES_KG:
        for x in (-60.0, 0.0, 60.0):
            t = standing_hold(m, x)
            print(fmt_row([m, "%+.0f" % x] + ["%.1f" % t[j] for j in JOINTS], w))
    print()


def run_checks():
    ok = True

    def expect(name, cond):
        nonlocal ok
        print("%-62s %s" % (name, "ok" if cond else "FAIL"))
        ok = ok and cond

    # 1. Existing 9 kg static table, and the 7 kg x2 column.
    t9 = static_table(9.0)
    expect("9 kg static abduction 36 kg-cm", round(t9["abduction"]) == 36)
    expect("9 kg static hip pitch 27 kg-cm", round(t9["hip_pitch"]) == 27)
    expect("9 kg static knee 64 kg-cm", round(t9["knee_pitch"]) == 64)
    expect("9 kg x2 = 72 / 54 / 128",
           [round(MARGIN * t9[j]) for j in JOINTS] == [72, 54, 128])
    t7 = static_table(7.0)
    expect("7 kg x2 = 56 / 42 / 100",
           [round(MARGIN * t7[j]) for j in JOINTS] == [56, 42, 100])
    # 2. Knee IK table of the doc (knee x -138 / -116 / -83 mm).
    expect("knee x at foot -60/0/+60 = -138/-116/-83",
           [round(knee_x(x)) for x in (-60.0, 0.0, 60.0)] == [-138, -116, -83])
    kx = knee_x(60.0)
    expect("knee lies L1 from hip and L2 from foot at foot +60",
           abs(math.hypot(kx, math.sqrt(L1 ** 2 - kx ** 2)) - L1) < 1e-9 and
           abs(math.hypot(60.0 - kx, math.sqrt(L1 ** 2 - kx ** 2) - HIP_H) - L2) < 1e-6)
    # 3. Duty 0.50: no overlap, peak = static, stance-RMS below peak.
    p = profile(9.0, 0.50)
    expect("duty 0.50 peak equals static (knee, hip, abd)",
           all(abs(p[j][0] - t9[j]) < 0.05 for j in JOINTS))
    expect("abduction RMS == peak (constant lever)",
           abs(p["abduction"][1] - p["abduction"][0]) < 1e-6)
    # 4. Whole-cycle RMS = stance RMS * sqrt(duty).
    expect("cycle RMS = stance RMS * sqrt(duty), all duties",
           all(abs(profile(9.0, d)[j][2] - profile(9.0, d)[j][1] * math.sqrt(d)) < 1e-6
               for d in DUTIES for j in JOINTS))
    # 5. Load sharing: equal-share peak never above conservative peak, and
    #    at duty 0.50 both coincide.
    pe, pc = profile(9.0, 0.65, "equal"), profile(9.0, 0.65, "conservative")
    expect("equal-share RMS <= conservative RMS at duty 0.65",
           all(pe[j][1] <= pc[j][1] + 1e-9 for j in JOINTS))
    expect("sharing modes identical at duty 0.50",
           all(abs(profile(9.0, 0.5, "equal")[j][1]
                   - profile(9.0, 0.5, "conservative")[j][1]) < 1e-9 for j in JOINTS))
    # 6. Impulse balance: mean vertical force per leg over a cycle = m/4.
    for d in DUTIES:
        tot = sum(9.0 / contacts((i + 0.5) / N_PHASE, d)
                  for i in range(N_PHASE) if (i + 0.5) / N_PHASE < d) / N_PHASE
        expect("equal sharing: mean leg force = m/4 at duty %.2f" % d,
               abs(tot - 9.0 / 4.0) < 1e-3)
    # 7. Scaling: torque is linear in mass.
    expect("7 kg profile = 7/9 of 9 kg profile",
           all(abs(profile(7.0, 0.6)[j][1] - profile(9.0, 0.6)[j][1] * 7 / 9) < 1e-6
               for j in JOINTS))
    # 8. Standing hold at foot x=0 hip pitch is zero (vertical force only).
    expect("standing hold hip pitch = 0 at foot x = 0",
           standing_hold(9.0)["hip_pitch"] == 0.0)
    print("ALL CHECKS PASSED" if ok else "CHECKS FAILED")
    return ok


def main(argv):
    print_static()
    print_profiles()
    if "--check" in argv:
        return 0 if run_checks() else 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
