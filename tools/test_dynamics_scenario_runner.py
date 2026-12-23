#!/usr/bin/env python3
"""Tests for tools/dynamics_scenario_runner.py."""

import copy
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parent
ROOT = TOOLS_DIR.parent
sys.path.insert(0, str(TOOLS_DIR))

import dynamics_scenario_runner as runner  # noqa: E402
import make_urdf  # noqa: E402


class HostKinematicsTest(unittest.TestCase):
    def setUp(self):
        self.host = runner.load_host_gait_model()

    def test_host_defaults_match_cpp_headers(self):
        self.assertEqual(self.host.l1_mm, 50.0)
        self.assertEqual(self.host.l2_mm, 60.0)
        self.assertEqual(self.host.hip_height_mm, 95.0)
        self.assertEqual(self.host.elbow_sign, 1)
        self.assertEqual(self.host.servo_center_deg, 90.0)
        self.assertEqual(self.host.phase_offset, (0.0, 0.5, 0.5, 0.0))
        self.assertEqual(self.host.knee_offset_deg, (-25.0, -25.0, -25.0, -25.0))

    def test_neutral_ik_and_servo_angles_match_bringup_reference(self):
        a1_rad, a2_rad = runner.inverse_kinematics(0.0, self.host.hip_height_mm, self.host)
        self.assertAlmostEqual(math.degrees(a1_rad), -33.5, delta=0.1)
        self.assertAlmostEqual(math.degrees(a2_rad), 60.8, delta=0.1)
        hip_deg, knee_deg = runner.to_servo_angles(
            0, math.degrees(a1_rad), math.degrees(a2_rad), self.host
        )
        self.assertAlmostEqual(hip_deg, 56.5, delta=0.1)
        self.assertAlmostEqual(knee_deg, 125.8, delta=0.1)

    def test_fk_ik_and_servo_roundtrip(self):
        for x in (-27.0, -18.0, 0.0, 18.0, 27.0):
            for z in (75.0, 81.0, 95.0):
                a1, a2 = runner.inverse_kinematics(x, z, self.host)
                x2, z2 = runner.forward_kinematics(a1, a2, self.host)
                self.assertAlmostEqual(x, x2, places=9)
                self.assertAlmostEqual(z, z2, places=9)
                for leg in range(4):
                    hip, knee = runner.to_servo_angles(
                        leg, math.degrees(a1), math.degrees(a2), self.host
                    )
                    b1, b2 = runner.from_servo_angles(leg, hip, knee, self.host)
                    self.assertAlmostEqual(math.degrees(a1), b1, places=9)
                    self.assertAlmostEqual(math.degrees(a2), b2, places=9)

    def test_unreachable_target_rejected(self):
        with self.assertRaisesRegex(ValueError, "unreachable"):
            runner.inverse_kinematics(0.0, self.host.max_reach_mm + 1.0, self.host)
        with self.assertRaisesRegex(ValueError, "unreachable"):
            runner.inverse_kinematics(0.0, self.host.min_reach_mm - 1.0, self.host)


class ScenarioRunnerEffectsTest(unittest.TestCase):
    def setUp(self):
        self.host = runner.load_host_gait_model()
        self.params = runner.load_dynamics_params()
        self.summaries = {
            s["scenario"]["name"]: s for s in runner.run_all()
        }

    def test_all_committed_scenarios_run_and_label_approximation(self):
        ordered = [s["scenario"]["name"] for s in runner.run_all()]
        self.assertEqual(
            ordered,
            [
                "gait_straight",
                "friction_low",
                "gait_turn_left",
                "imu_noise",
                "servo_lag",
                "voltage_low",
            ],
        )
        for name, summary in self.summaries.items():
            with self.subTest(scenario=name):
                self.assertIn("NOT a physics engine", summary["model_kind"])
                self.assertIn("kinematic-plus-effects", summary["model_kind"])
                self.assertIsNone(summary["pass_criteria"])

    def test_straight_baseline_matches_urdf_servo_range_and_diagonal_symmetry(self):
        base = self.summaries["gait_straight"]
        fl_hip = base["per_servo"]["FL_hip"]
        fl_knee = base["per_servo"]["FL_knee"]
        self.assertAlmostEqual(fl_hip["min_cmd_deg"], make_urdf.HIP_SERVO_RANGE[0], delta=0.2)
        self.assertAlmostEqual(fl_hip["max_cmd_deg"], make_urdf.HIP_SERVO_RANGE[1], delta=0.2)
        self.assertAlmostEqual(fl_knee["min_cmd_deg"], make_urdf.KNEE_SERVO_RANGE[0], delta=0.2)
        self.assertAlmostEqual(fl_knee["max_cmd_deg"], make_urdf.KNEE_SERVO_RANGE[1], delta=0.2)

        self.assertEqual(base["per_servo"]["FL_hip"], base["per_servo"]["RR_hip"])
        self.assertEqual(base["per_servo"]["FR_knee"], base["per_servo"]["RL_knee"])
        self.assertEqual(base["metrics"]["max_lag_error_deg"], 0.0)
        self.assertIsNone(base["metrics"]["max_lag_error_servo"])
        self.assertEqual(base["metrics"]["estimated_slip_distance_total_mm"], 0.0)
        self.assertEqual(base["effects"]["voltage_scale"], 1.0)

    def test_servo_lag_produces_lag_error_and_damps_actual_steps(self):
        base = self.summaries["gait_straight"]
        lag = self.summaries["servo_lag"]
        self.assertGreater(lag["metrics"]["max_lag_error_deg"], 0.0)
        self.assertGreater(lag["metrics"]["rms_lag_error_deg"], 0.0)
        self.assertIsNotNone(lag["metrics"]["max_lag_error_servo"])
        self.assertGreater(lag["metrics"]["max_foot_tracking_error_mm"], 0.0)
        self.assertEqual(
            lag["metrics"]["max_commanded_servo_step_deg"],
            base["metrics"]["max_commanded_servo_step_deg"],
        )
        self.assertLess(
            lag["metrics"]["max_actual_servo_step_deg"],
            lag["metrics"]["max_commanded_servo_step_deg"],
        )

        # Larger time constant increases RMS lag error monotonically.
        base_scenario = runner.load_scenarios(selected=["servo_lag"])[0]
        higher_lag = copy.deepcopy(base_scenario)
        higher_lag["servo"]["lag_time_constant_s"] = 0.12
        higher = runner.run_scenario(higher_lag, self.params, self.host)
        self.assertGreater(
            higher["metrics"]["rms_lag_error_deg"],
            lag["metrics"]["rms_lag_error_deg"],
        )

    def test_voltage_scaling_reduces_limits_and_interacts_with_lag_and_rate_cap(self):
        base = self.summaries["gait_straight"]
        low_v = self.summaries["voltage_low"]

        self.assertAlmostEqual(low_v["effects"]["voltage_scale"], 4.8 / 6.0, places=6)
        self.assertAlmostEqual(
            low_v["effects"]["effective_effort_limit_nm"],
            self.params["servo_effort_limit"]["value"],
            places=6,
        )
        self.assertLess(
            low_v["effects"]["effective_velocity_limit_deg_s"],
            base["effects"]["effective_velocity_limit_deg_s"],
        )
        self.assertGreater(
            low_v["metrics"]["peak_effort_utilization"],
            base["metrics"]["peak_effort_utilization"],
        )
        self.assertGreater(
            low_v["metrics"]["peak_velocity_utilization"],
            base["metrics"]["peak_velocity_utilization"],
        )

        # Combined lag + low voltage scales effective lag up by 1 / voltage_scale.
        lag_scenario = runner.load_scenarios(selected=["servo_lag"])[0]
        lag_low_v = copy.deepcopy(lag_scenario)
        lag_low_v["supply"]["voltage_v"] = 4.8
        combined = runner.run_scenario(lag_low_v, self.params, self.host)
        self.assertAlmostEqual(
            combined["effects"]["effective_lag_time_constant_s"],
            0.05 / 0.8,
            places=6,
        )
        self.assertGreater(
            combined["metrics"]["rms_lag_error_deg"],
            self.summaries["servo_lag"]["metrics"]["rms_lag_error_deg"],
        )

        # Severe brownout saturates the voltage-scaled servo velocity limit directly.
        brownout = copy.deepcopy(runner.load_scenarios(selected=["gait_straight"])[0])
        brownout["supply"]["voltage_v"] = 0.5
        sat = runner.run_scenario(brownout, self.params, self.host)
        max_allowed = sat["effects"]["effective_velocity_limit_deg_s"] * sat["scenario"]["dt_s"]
        self.assertGreater(sat["metrics"]["rate_limited_step_count"], 0)
        self.assertLessEqual(sat["metrics"]["max_actual_servo_step_deg"], max_allowed + 1e-4)
        self.assertGreater(sat["metrics"]["max_lag_error_deg"], 0.0)

    def test_friction_limited_slip_model_and_zero_friction_edge_case(self):
        base = self.summaries["gait_straight"]
        low_mu = self.summaries["friction_low"]
        self.assertEqual(base["metrics"]["estimated_slip_distance_total_mm"], 0.0)
        self.assertGreater(low_mu["metrics"]["estimated_slip_distance_total_mm"], 0.0)
        self.assertGreater(low_mu["metrics"]["slip_step_count"], 0)
        self.assertAlmostEqual(
            low_mu["metrics"]["estimated_slip_distance_per_leg_mean_mm"],
            low_mu["metrics"]["estimated_slip_distance_total_mm"] / 4.0,
            places=3,
        )

        # Lower friction monotonically increases slip; mu=0 slips 100% of stance motion.
        scenario_mu0 = copy.deepcopy(runner.load_scenarios(selected=["friction_low"])[0])
        scenario_mu0["surface"]["friction_coefficient"] = 0.0
        zero_mu = runner.run_scenario(scenario_mu0, self.params, self.host)
        self.assertGreater(
            zero_mu["metrics"]["estimated_slip_distance_total_mm"],
            low_mu["metrics"]["estimated_slip_distance_total_mm"],
        )

    def test_zero_friction_slip_splits_phase_boundaries_exactly(self):
        # One full cycle of the default 36 mm gait with mu=0 and lag=0 must slip
        # exactly 36 mm per leg (100% of stance travel), with no touchdown swing
        # bleed-in and no dropped liftoff stance segment.
        base = runner.load_scenarios(selected=["gait_straight"])[0]
        one_cycle = copy.deepcopy(base)
        one_cycle["duration_s"] = one_cycle["gait"]["cycle_period_s"]
        one_cycle["surface"]["friction_coefficient"] = 0.0
        res = runner.run_scenario(one_cycle, self.params, self.host)

        for leg in runner.LEG_NAMES:
            self.assertEqual(res["metrics"]["estimated_slip_distance_per_leg_mm"][leg], 36.0)
            self.assertEqual(res["per_leg"][leg]["estimated_slip_mm"], 36.0)
        self.assertEqual(res["metrics"]["estimated_slip_distance_per_leg_mean_mm"], 36.0)
        self.assertEqual(res["metrics"]["estimated_slip_distance_total_mm"], 144.0)
        self.assertEqual(res["metrics"]["slip_step_count"], 80)

        # Half-cycle isolates both boundaries:
        # - FL/RR run pure stance [0, 0.5] ending at liftoff -> exactly 36.0 mm.
        # - FR/RL run pure swing [0.5, 1.0] ending at touchdown -> exactly 0.0 mm.
        half_cycle = copy.deepcopy(one_cycle)
        half_cycle["duration_s"] = one_cycle["gait"]["cycle_period_s"] / 2.0
        half_res = runner.run_scenario(half_cycle, self.params, self.host)
        self.assertEqual(half_res["metrics"]["estimated_slip_distance_per_leg_mm"]["FL"], 36.0)
        self.assertEqual(half_res["metrics"]["estimated_slip_distance_per_leg_mm"]["RR"], 36.0)
        self.assertEqual(half_res["metrics"]["estimated_slip_distance_per_leg_mm"]["FR"], 0.0)
        self.assertEqual(half_res["metrics"]["estimated_slip_distance_per_leg_mm"]["RL"], 0.0)
        self.assertEqual(half_res["metrics"]["estimated_slip_distance_total_mm"], 72.0)

        # Interior phase-boundary splits (non-grid duty, odd steps_per_cycle,
        # and double boundary crossing within one step) also total exactly 36 mm/leg.
        for duty, spc in ((0.42, 40), (1.0 / 3.0, 40), (0.75, 40), (0.5, 25), (0.1, 4)):
            with self.subTest(duty=duty, steps_per_cycle=spc):
                sc = copy.deepcopy(one_cycle)
                sc["gait"]["duty"] = duty
                sc["gait"]["steps_per_cycle"] = spc
                split_res = runner.run_scenario(sc, self.params, self.host)
                for leg in runner.LEG_NAMES:
                    self.assertEqual(
                        split_res["metrics"]["estimated_slip_distance_per_leg_mm"][leg],
                        36.0,
                    )

        # Turning scales per-side stance travel: left 18 mm, right 54 mm per cycle.
        turn_cycle = copy.deepcopy(runner.load_scenarios(selected=["gait_turn_left"])[0])
        turn_cycle["duration_s"] = turn_cycle["gait"]["cycle_period_s"]
        turn_cycle["surface"]["friction_coefficient"] = 0.0
        turn_res = runner.run_scenario(turn_cycle, self.params, self.host)
        self.assertEqual(turn_res["metrics"]["estimated_slip_distance_per_leg_mm"]["FL"], 18.0)
        self.assertEqual(turn_res["metrics"]["estimated_slip_distance_per_leg_mm"]["RL"], 18.0)
        self.assertEqual(turn_res["metrics"]["estimated_slip_distance_per_leg_mm"]["FR"], 54.0)
        self.assertEqual(turn_res["metrics"]["estimated_slip_distance_per_leg_mm"]["RR"], 54.0)

    def test_repeated_cycle_duty_boundary_phase_stability(self):
        base = runner.load_scenarios(selected=["gait_straight"])[0]
        # Verify per-cycle indexing keeps duty-boundary samples identical across 10 cycles.
        for duty, spc in ((0.3, 10), (0.4, 40), (0.6, 10), (0.7, 40)):
            gait_cfg = copy.deepcopy(base["gait"])
            gait_cfg["duty"] = duty
            gait_cfg["steps_per_cycle"] = spc
            with self.subTest(duty=duty, steps_per_cycle=spc):
                cycle0 = [
                    tuple(
                        runner.foot_position(
                            runner.cycle_phase(step, spc) + self.host.phase_offset[j],
                            j,
                            gait_cfg,
                            self.host,
                        )
                        for j in range(4)
                    )
                    for step in range(spc)
                ]
                for cyc in range(1, 10):
                    for step in range(spc):
                        k = cyc * spc + step
                        sample = tuple(
                            runner.foot_position(
                                runner.cycle_phase(k, spc) + self.host.phase_offset[j],
                                j,
                                gait_cfg,
                                self.host,
                            )
                            for j in range(4)
                        )
                        self.assertEqual(sample, cycle0[step])

        # End-to-end check: duty=0.3 with direction=-1 drifted in peak_static_torque_nm
        # across cycles when phase used float wrapping (k / steps_per_cycle) % 1.0.
        for spc in (10, 40):
            with self.subTest(end_to_end_spc=spc):
                sc1 = copy.deepcopy(base)
                sc1["gait"]["duty"] = 0.3
                sc1["gait"]["steps_per_cycle"] = spc
                sc1["gait"]["direction"] = -1
                sc1["surface"]["friction_coefficient"] = 0.0
                sc1["duration_s"] = sc1["gait"]["cycle_period_s"]

                sc5 = copy.deepcopy(sc1)
                sc5["duration_s"] = sc1["gait"]["cycle_period_s"] * 5
                sc10 = copy.deepcopy(sc1)
                sc10["duration_s"] = sc1["gait"]["cycle_period_s"] * 10

                res1 = runner.run_scenario(sc1, self.params, self.host)
                res5 = runner.run_scenario(sc5, self.params, self.host)
                res10 = runner.run_scenario(sc10, self.params, self.host)

                self.assertEqual(
                    res5["metrics"]["peak_static_torque_nm"],
                    res1["metrics"]["peak_static_torque_nm"],
                )
                self.assertEqual(
                    res10["metrics"]["peak_static_torque_nm"],
                    res1["metrics"]["peak_static_torque_nm"],
                )
                self.assertEqual(res1["metrics"]["estimated_slip_distance_total_mm"], 144.0)
                self.assertEqual(res5["metrics"]["estimated_slip_distance_total_mm"], 720.0)
                self.assertEqual(res10["metrics"]["estimated_slip_distance_total_mm"], 1440.0)

    def test_duration_shorter_than_one_dt_honours_floor_rule_with_zero_motion(self):
        base = runner.load_scenarios(selected=["gait_straight"])[0]
        dt_s = base["gait"]["cycle_period_s"] / base["gait"]["steps_per_cycle"]

        for duration_s in (dt_s * 0.25, dt_s * 0.99, math.nextafter(dt_s, 0.0)):
            with self.subTest(duration_s=duration_s):
                sc = copy.deepcopy(base)
                sc["duration_s"] = duration_s
                sc["surface"]["friction_coefficient"] = 0.0
                sc["servo"]["lag_time_constant_s"] = 0.05
                sc["supply"]["voltage_v"] = 0.5
                res = runner.run_scenario(sc, self.params, self.host)
                m = res["metrics"]

                self.assertEqual(res["scenario"]["sample_count"], 1)
                self.assertEqual(m["max_commanded_servo_step_deg"], 0.0)
                self.assertIsNone(m["max_commanded_servo_step_servo"])
                self.assertEqual(m["max_actual_servo_step_deg"], 0.0)
                self.assertIsNone(m["max_actual_servo_step_servo"])
                self.assertEqual(m["max_commanded_servo_rate_deg_s"], 0.0)
                self.assertEqual(m["max_actual_servo_rate_deg_s"], 0.0)
                self.assertEqual(m["max_lag_error_deg"], 0.0)
                self.assertIsNone(m["max_lag_error_servo"])
                self.assertEqual(m["rms_lag_error_deg"], 0.0)
                self.assertEqual(m["max_foot_tracking_error_mm"], 0.0)
                self.assertEqual(m["rate_limited_step_count"], 0)
                self.assertEqual(m["peak_velocity_utilization"], 0.0)
                self.assertEqual(m["estimated_slip_distance_total_mm"], 0.0)
                self.assertEqual(m["slip_step_count"], 0)
                self.assertEqual(m["max_required_friction"], 0.0)

                md = runner.format_scenario_markdown(res)
                self.assertIn("(none)", md)

        # Exactly one dt step produces 2 samples and non-zero motion.
        one_step = copy.deepcopy(base)
        one_step["duration_s"] = dt_s
        one_step["surface"]["friction_coefficient"] = 0.0
        one_step_res = runner.run_scenario(one_step, self.params, self.host)
        self.assertEqual(one_step_res["scenario"]["sample_count"], 2)
        self.assertGreater(one_step_res["metrics"]["max_commanded_servo_step_deg"], 0.0)
        self.assertGreater(one_step_res["metrics"]["estimated_slip_distance_total_mm"], 0.0)

    def test_turn_left_scales_per_side_strides_and_increases_demand(self):
        base = self.summaries["gait_straight"]
        turn = self.summaries["gait_turn_left"]
        self.assertAlmostEqual(turn["per_leg"]["FL"]["stride_mm"], 18.0, places=4)
        self.assertAlmostEqual(turn["per_leg"]["RL"]["stride_mm"], 18.0, places=4)
        self.assertAlmostEqual(turn["per_leg"]["FR"]["stride_mm"], 54.0, places=4)
        self.assertAlmostEqual(turn["per_leg"]["RR"]["stride_mm"], 54.0, places=4)
        self.assertGreater(
            turn["metrics"]["max_commanded_servo_step_deg"],
            base["metrics"]["max_commanded_servo_step_deg"],
        )
        self.assertGreater(
            turn["metrics"]["max_required_friction"],
            base["metrics"]["max_required_friction"],
        )

    def test_reverse_direction_and_non_half_duty_cycles(self):
        base_scenario = runner.load_scenarios(selected=["gait_straight"])[0]
        for label, updates in (
            ("reverse", {"direction": -1}),
            ("flight_duty", {"duty": 0.4}),
            ("overlap_duty", {"duty": 0.75}),
        ):
            with self.subTest(case=label):
                sc = copy.deepcopy(base_scenario)
                sc["gait"].update(updates)
                res = runner.run_scenario(sc, self.params, self.host)
                self.assertGreater(res["metrics"]["max_commanded_servo_step_deg"], 0.0)
                self.assertGreaterEqual(res["metrics"]["estimated_slip_distance_total_mm"], 0.0)
                self.assertGreater(res["metrics"]["peak_static_torque_nm"], 0.0)

    def test_imu_noise_stays_unmodelled_without_invented_feedback(self):
        base = self.summaries["gait_straight"]
        imu = self.summaries["imu_noise"]
        self.assertEqual(imu["metrics"], base["metrics"])
        imu_note = imu["unmeasured_parameters"]["imu_noise_density"]
        self.assertIsNone(imu_note["value"])
        self.assertIn("not modelled", imu_note["note"])
        self.assertIn("gyro_noise_rad_s=0.01", imu_note["note"])
        self.assertIn("accel_noise_m_s2=0.1", imu_note["note"])

    def test_unmeasured_parameters_stay_null_and_degrade_to_not_modelled(self):
        base = self.summaries["gait_straight"]
        expected_unmeasured = {
            "joint_damping",
            "joint_friction",
            "servo_lag_time_constant",
            "foot_friction_coefficient",
            "foot_restitution",
            "foot_contact_stiffness",
            "imu_noise_density",
        }
        self.assertEqual(set(base["unmeasured_parameters"]), expected_unmeasured)
        for name, record in base["unmeasured_parameters"].items():
            self.assertIsNone(record["value"], name)
            self.assertEqual(record["status"], "unmeasured", name)
            self.assertIn("not modelled", record["note"].lower(), name)

        # Mutate link_mass, servo_effort_limit, servo_velocity_limit to unmeasured/null.
        mutated_params = copy.deepcopy(self.params)
        for key in ("link_mass", "servo_effort_limit", "servo_velocity_limit"):
            mutated_params[key]["value"] = None
            mutated_params[key]["status"] = "unmeasured"
        runner.validate_dynamics_params(mutated_params)

        scenario = runner.load_scenarios(selected=["voltage_low"])[0]
        degraded = runner.run_scenario(scenario, mutated_params, self.host)
        self.assertIsNone(degraded["effects"]["total_mass_kg"])
        self.assertIsNone(degraded["effects"]["effective_velocity_limit_deg_s"])
        self.assertIsNone(degraded["effects"]["effective_effort_limit_nm"])
        self.assertIsNone(degraded["metrics"]["rate_limited_step_count"])
        self.assertIsNone(degraded["metrics"]["peak_velocity_utilization"])
        self.assertIsNone(degraded["metrics"]["peak_static_torque_nm"])
        self.assertIsNone(degraded["metrics"]["peak_effort_utilization"])
        for key in ("link_mass", "servo_effort_limit", "servo_velocity_limit"):
            self.assertIsNone(degraded["unmeasured_parameters"][key]["value"])
            self.assertIn("not modelled", degraded["unmeasured_parameters"][key]["note"])

        md = runner.format_scenario_markdown(degraded)
        self.assertIn("| Effective servo velocity limit | not modelled |", md)
        self.assertIn("| Effective servo effort limit | not modelled |", md)
        self.assertIn("| Peak effort utilization | not modelled |", md)
        comp_md = runner.format_comparison_markdown([degraded])
        self.assertIn("| not modelled |", comp_md)


class CliAndDeterminismTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp)

    def run_cli(self, *args):
        return subprocess.run(
            [sys.executable, str(TOOLS_DIR / "dynamics_scenario_runner.py"), *args],
            cwd=ROOT,
            capture_output=True,
            text=True,
            timeout=60,
        )

    def test_cli_writes_deterministic_per_scenario_and_comparison_files(self):
        out1 = self.tmp / "run1"
        out2 = self.tmp / "run2"

        res1 = self.run_cli("--output-dir", str(out1))
        res2 = self.run_cli("--output-dir", str(out2))
        self.assertEqual(res1.returncode, 0, res1.stderr)
        self.assertEqual(res2.returncode, 0, res2.stderr)
        self.assertEqual(res1.stdout, res2.stdout)
        self.assertIn("NOT a physics engine", res1.stdout)

        expected_files = {"comparison.md", "comparison.json"}
        for name in (
            "gait_straight",
            "friction_low",
            "gait_turn_left",
            "imu_noise",
            "servo_lag",
            "voltage_low",
        ):
            expected_files.add(f"{name}.summary.json")
            expected_files.add(f"{name}.summary.md")

        actual_files = {p.name for p in out1.iterdir()}
        self.assertEqual(actual_files, expected_files)

        for filename in sorted(expected_files):
            bytes1 = (out1 / filename).read_bytes()
            bytes2 = (out2 / filename).read_bytes()
            self.assertEqual(bytes1, bytes2, f"non-deterministic output: {filename}")
            self.assertNotIn(b"\r\n", bytes1, f"expected LF endings: {filename}")

        comparison = json.loads((out1 / "comparison.json").read_text(encoding="utf-8"))
        self.assertEqual(comparison["scenario_count"], 6)
        self.assertIn("NOT a physics engine", comparison["model_kind"])
        self.assertIsNone(comparison["pass_criteria"])

    def test_cli_json_format_and_scenario_filter_and_single_file(self):
        res = self.run_cli("--format", "json", "--scenario", "servo_lag", "--scenario", "gait_straight")
        self.assertEqual(res.returncode, 0, res.stderr)
        payload = json.loads(res.stdout)
        self.assertEqual(
            [s["scenario"]["name"] for s in payload["scenarios"]],
            ["gait_straight", "servo_lag"],
        )

        single = self.run_cli(
            "--format", "json",
            "--scenarios", str(ROOT / "simulation/scenarios/friction_low.json"),
        )
        self.assertEqual(single.returncode, 0, single.stderr)
        single_payload = json.loads(single.stdout)
        self.assertEqual(single_payload["scenario_count"], 1)
        self.assertEqual(single_payload["scenarios"][0]["scenario"]["name"], "friction_low")

    def test_cli_rejects_invalid_inputs_cleanly(self):
        # Unknown scenario filter
        bad_filter = self.run_cli("--scenario", "does_not_exist")
        self.assertEqual(bad_filter.returncode, 1)
        self.assertIn("ERROR:", bad_filter.stderr)

        # Scenario with pass_criteria rejected
        bad_dir = self.tmp / "bad_scenarios"
        bad_dir.mkdir()
        raw = json.loads((ROOT / "simulation/scenarios/gait_straight.json").read_text())
        raw["pass_criteria"] = {"max_slip_mm": 1.0}
        (bad_dir / "gait_straight.json").write_text(json.dumps(raw), encoding="utf-8")
        bad_sc = self.run_cli("--scenarios", str(bad_dir))
        self.assertEqual(bad_sc.returncode, 1)
        self.assertIn("unexpected keys", bad_sc.stderr)

        # Unreachable gait target rejected
        unreach_dir = self.tmp / "unreachable"
        unreach_dir.mkdir()
        raw2 = json.loads((ROOT / "simulation/scenarios/gait_straight.json").read_text())
        raw2["gait"]["stride_mm"] = 250.0
        (unreach_dir / "gait_straight.json").write_text(json.dumps(raw2), encoding="utf-8")
        unreach = self.run_cli("--scenarios", str(unreach_dir))
        self.assertEqual(unreach.returncode, 1)
        self.assertIn("unreachable", unreach.stderr)

        # Non-null unmeasured parameter rejected
        bad_params = json.loads((ROOT / "simulation/dynamics_params.json").read_text())
        bad_params["joint_damping"]["value"] = 0.01
        bad_params_path = self.tmp / "bad_params.json"
        bad_params_path.write_text(json.dumps(bad_params), encoding="utf-8")
        res_params = self.run_cli("--params", str(bad_params_path))
        self.assertEqual(res_params.returncode, 1)
        self.assertIn("null if and only if", res_params.stderr)


if __name__ == "__main__":
    unittest.main()
