#!/usr/bin/env python3
"""Reproduce the issue #75 desk estimates with Python 3.9 or later."""

import argparse
import math

UPPER_MM = 180.0
LOWER_MM = 200.0
HIP_MM = 300.0
HALF_STRIDE_MM = 60.0
LIFT_MM = 40.0
DUTY = 0.60
MARGIN = 2.0
NM_PER_KGFCM = 0.0980665
MASSES_KG = (7, 9)


def knee(x, z):
    """Return positive flexion in radians and vertical-force arm in mm."""
    cosine = (x*x + z*z - UPPER_MM**2 - LOWER_MM**2) / (2*UPPER_MM*LOWER_MM)
    flexion = math.acos(cosine)
    upper_angle = math.atan2(x, z) - math.atan2(
        LOWER_MM * math.sin(flexion), UPPER_MM + LOWER_MM * cosine
    )
    return flexion, x - UPPER_MM * math.sin(upper_angle)


def gait(samples):
    """Sample each phase, with speeds normalized to a 1 Hz cycle."""
    for stance, fraction in ((True, DUTY), (False, 1 - DUTY)):
        direction = 1 if stance else -1
        lift = 0 if stance else LIFT_MM
        for index in range(samples + 1):
            phase = math.pi * index / samples
            x = direction * HALF_STRIDE_MM * math.cos(phase)
            z = HIP_MM - lift * math.sin(phase)**2
            dx = -direction * HALF_STRIDE_MM * math.sin(phase) * math.pi / fraction
            dz = -lift * math.sin(2 * phase) * math.pi / fraction
            angle, arm = knee(x, z)
            rate = -(x*dx + z*dz) / (UPPER_MM * LOWER_MM * math.sin(angle))
            yield stance, angle, abs(math.degrees(rate)), arm


def peak_torque(cycle, mass, ratio, efficiency, margin=MARGIN):
    return max(
        mass / 2 * abs(arm) / 10 * margin / (ratio(angle) * efficiency)
        for stance, angle, _, arm in cycle if stance
    )


def drive_cases(cycle):
    angles = [angle for _, angle, _, _ in cycle]
    minimum, maximum = min(angles), max(angles)
    knee_travel = math.degrees(maximum - minimum)
    for ratio, efficiencies in ((1, (1.0,)), (2, (0.85, 0.95)),
                                (2.5, (0.85, 0.95)), (3, (0.85, 0.95))):
        for efficiency in efficiencies:
            yield f'{ratio:g}:1', efficiency, lambda angle, ratio=ratio: ratio, ratio * knee_travel

    # Integral of a linear ratio equals its endpoint average times knee travel.
    def linkage(angle):
        return 2.8 - 1.3 * (angle - minimum) / (maximum - minimum)

    for efficiency in (0.85, 0.95):
        yield 'linkage', efficiency, linkage, (2.8 + 1.5) / 2 * knee_travel


def check():
    assert math.isclose(knee(0, UPPER_MM + LOWER_MM)[0], 0)
    for x, expected in ((-60, 78), (0, 116), (60, 143)):
        assert abs(knee(x, HIP_MM)[1] - expected) < 1.0
    coarse, fine = list(gait(1000)), list(gait(2000))
    for cycle in (coarse, fine):
        direct = peak_torque(cycle, 9, lambda angle: 1, 1)
        assert 128 < direct < 130
        reduced = peak_torque(cycle, 9, lambda angle: 2, 0.9)
        assert math.isclose(reduced, direct / 1.8)
        assert math.isclose(
            peak_torque(cycle, 9, lambda angle: 1, 1, margin=1), direct / 2
        )
    for case_a, case_b in zip(drive_cases(coarse), drive_cases(fine)):
        speed_a = max(case_a[2](angle) * rate for _, angle, rate, _ in coarse)
        speed_b = max(case_b[2](angle) * rate for _, angle, rate, _ in fine)
        assert math.isclose(speed_a, speed_b, rel_tol=1e-5)
    print('Knee drive checks passed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='run numerical checks')
    args = parser.parse_args()
    if args.check:
        check()
        return

    cycle = list(gait(2000))
    for label, points in (('stance', [p for p in cycle if p[0]]), ('full cycle', cycle)):
        angles = [math.degrees(angle) for _, angle, _, _ in points]
        print(f'{label}: {min(angles):.1f} to {max(angles):.1f} deg, '
              f'peak {max(rate for _, _, rate, _ in points):.1f} deg/s per Hz')

    print('Input requirements (torque in kgf cm; peak speed in deg/s per Hz)')
    print('Drive    Eff.  Peak 7kg  Peak 9kg  Static 7kg  Static 9kg  Travel  Speed')
    for name, efficiency, ratio, travel in drive_cases(cycle):
        torques = [
            peak_torque(cycle, mass, ratio, efficiency, margin)
            for margin in (MARGIN, 1) for mass in MASSES_KG
        ]
        speed = max(ratio(angle) * rate for _, angle, rate, _ in cycle)
        print(f'{name:7} {efficiency:5.2f} ' +
              ' '.join(f'{torque:10.1f}' for torque in torques) +
              f' {travel:7.1f} {speed:7.1f}')

    torque = peak_torque(cycle, 9, lambda angle: 1, 1)
    for backlash, stiffness in ((0.5, 1000), (1, 500), (2, 250)):
        deflection = math.degrees(torque * NM_PER_KGFCM / stiffness)
        error = backlash + deflection
        tip = LOWER_MM * math.radians(error)
        print(f'{backlash:g} deg lash, {stiffness} Nm/rad: {deflection:.2f} deg flex, '
              f'{error:.2f} deg combined, {tip:.1f} mm foot displacement')
    for delta_kg, delta_mm, delta_jpy in ((0.10, 5, 5000), (0.20, 10, 15000)):
        mass = 5.90 + 4 * delta_kg
        added_torque = torque * 4 * delta_kg / 9
        print(f'{delta_kg:.2f} kg, {delta_mm} mm lateral growth and JPY {delta_jpy:,} '
              f'per knee: {mass:.2f} kg nominal, +{added_torque:.1f} kgf cm knee load, '
              f'+{2 * delta_mm} mm lateral span, +JPY {4 * delta_jpy:,}')


if __name__ == '__main__':
    main()
