#!/usr/bin/env python3
"""Tests for the MuJoCo feasibility runner and its opt-in CLI flags."""

import contextlib
import copy
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parent
RECORDED_RESULT = REPO_ROOT / "simulation" / "spawn_height_fix" / "default.json"
TOOL_PATH = TOOLS_DIR / "mujoco_feasibility.py"

sys.path.insert(0, str(TOOLS_DIR))
import mujoco_feasibility as runner  # noqa: E402

try:
    import mujoco as _real_mujoco
    import numpy as _real_numpy
except ImportError:
    _real_mujoco = None
    _real_numpy = None


# --- Minimal stdlib-only numpy & mujoco stubs for fast deterministic runs ---

def _to_nested_list(value):
    if isinstance(value, _FakeArray):
        return copy.deepcopy(value._data)
    if isinstance(value, (list, tuple)):
        return [_to_nested_list(v) for v in value]
    return value


def _flatten(nested):
    if isinstance(nested, list):
        out = []
        for item in nested:
            out.extend(_flatten(item))
        return out
    return [nested]


def _infer_shape(nested):
    if not isinstance(nested, list):
        return ()
    if not nested:
        return (0,)
    return (len(nested),) + _infer_shape(nested[0])


def _reshape_flat(flat, shape):
    if not shape:
        return flat[0]
    if len(shape) == 1:
        return list(flat[:shape[0]])
    stride = 1
    for dim in shape[1:]:
        stride *= dim
    return [
        _reshape_flat(flat[i * stride:(i + 1) * stride], shape[1:])
        for i in range(shape[0])
    ]


def _apply_unary(nested, fn):
    if isinstance(nested, list):
        return [_apply_unary(v, fn) for v in nested]
    return fn(nested)


def _apply_binary(a, b, fn):
    if isinstance(a, list) and isinstance(b, list):
        if len(a) == len(b):
            return [_apply_binary(x, y, fn) for x, y in zip(a, b)]
        # Trailing-axis broadcast (e.g. (N, 8) op (8,))
        if a and isinstance(a[0], list):
            return [_apply_binary(row, b, fn) for row in a]
        if b and isinstance(b[0], list):
            return [_apply_binary(a, row, fn) for row in b]
        raise ValueError(f"Incompatible shapes: {len(a)} vs {len(b)}")
    if isinstance(a, list):
        return [_apply_binary(x, b, fn) for x in a]
    if isinstance(b, list):
        return [_apply_binary(a, y, fn) for y in b]
    return fn(a, b)


class _FakeArray:
    def __init__(self, data):
        self._data = _to_nested_list(data)

    @property
    def shape(self):
        return _infer_shape(self._data)

    def __len__(self):
        return len(self._data)

    def __iter__(self):
        for item in self._data:
            yield _FakeArray(item) if isinstance(item, list) else item

    def copy(self):
        return _FakeArray(self._data)

    def reshape(self, *shape):
        if len(shape) == 1 and isinstance(shape[0], tuple):
            shape = shape[0]
        return _FakeArray(_reshape_flat(_flatten(self._data), shape))

    def sum(self):
        return sum(_flatten(self._data))

    def mean(self):
        flat = _flatten(self._data)
        return sum(flat) / len(flat)

    def min(self):
        return min(_flatten(self._data))

    def max(self):
        return max(_flatten(self._data))

    def any(self):
        return any(_flatten(self._data))

    def all(self):
        return all(_flatten(self._data))

    def __getitem__(self, key):
        if isinstance(key, tuple):
            return self._get_tuple(self._data, key)
        if isinstance(key, list):
            return _FakeArray([self._data[i] for i in key])
        if isinstance(key, slice):
            return _FakeArray(self._data[key])
        item = self._data[key]
        return _FakeArray(item) if isinstance(item, list) else item

    def _get_tuple(self, node, keys):
        first, *rest = keys
        if isinstance(first, slice):
            selected = node[first]
            if not rest:
                return _FakeArray(selected)
            res = [self._get_tuple(item, rest) for item in selected]
            return _FakeArray([_to_nested_list(r) for r in res])
        item = node[first]
        if not rest:
            return _FakeArray(item) if isinstance(item, list) else item
        return self._get_tuple(item, rest)

    def __setitem__(self, key, value):
        val = _to_nested_list(value)
        if isinstance(key, list):
            for idx, v in zip(key, val):
                self._data[idx] = v
        elif isinstance(key, slice):
            self._data[key] = val
        else:
            self._data[key] = val

    def _binop(self, other, fn):
        rhs = other._data if isinstance(other, _FakeArray) else other
        return _FakeArray(_apply_binary(self._data, rhs, fn))

    def __add__(self, other):
        return self._binop(other, lambda a, b: a + b)

    def __sub__(self, other):
        return self._binop(other, lambda a, b: a - b)

    def __mul__(self, other):
        return self._binop(other, lambda a, b: a * b)

    def __matmul__(self, other):
        return _FakeArray([sum(v * c for v, c in zip(self, col)) for col in zip(*other)])

    def __lt__(self, other):
        return self._binop(other, lambda a, b: a < b)

    def __gt__(self, other):
        return self._binop(other, lambda a, b: a > b)

    def __ge__(self, other):
        return self._binop(other, lambda a, b: a >= b)

    def __or__(self, other):
        return self._binop(other, lambda a, b: bool(a) or bool(b))


def _clip_values(val, lo, hi):
    if isinstance(val, list):
        lo_seq = lo if isinstance(lo, list) else [lo] * len(val)
        hi_seq = hi if isinstance(hi, list) else [hi] * len(val)
        return [_clip_values(v, l, h) for v, l, h in zip(val, lo_seq, hi_seq)]
    return min(max(val, lo), hi)


def _make_fake_numpy():
    mod = types.ModuleType("numpy")
    mod.array = lambda obj: _FakeArray(obj)
    mod.zeros = lambda shape: _FakeArray(
        _reshape_flat([0.0] * (shape if isinstance(shape, int) else math.prod(shape)),
                      (shape,) if isinstance(shape, int) else shape)
    )
    mod.radians = lambda arr: _FakeArray(_apply_unary(_to_nested_list(arr), math.radians))
    mod.isfinite = lambda arr: _FakeArray(_apply_unary(_to_nested_list(arr), math.isfinite))
    mod.abs = lambda arr: _FakeArray(_apply_unary(_to_nested_list(arr), abs))
    mod.clip = lambda arr, a_min, a_max: _FakeArray(
        _clip_values(_to_nested_list(arr), _to_nested_list(a_min), _to_nested_list(a_max))
    )
    return mod


def _quat_about_x(angle_deg):
    half = math.radians(angle_deg) / 2.0
    return [math.cos(half), math.sin(half), 0.0, 0.0]


def _make_fake_mujoco(step_script, timestep_s=0.001, load_error=None,
                      jnt_range=None, recorded_ctrls=None, init_ctrls=None,
                      init_force_ranges=None, init_gains=None):
    """Build a synthetic MuJoCo module driven by a list of per-step dicts.

    Each entry in `step_script` may set:
      - pos: [x, y, z]
      - quat: [w, x, y, z]
      - q_joints: list of 8 joint angles (rad)
      - contacts: list of (geom_name_1, geom_name_2)
      - geom_z: world Z coordinates by geom name (m)
      - contact_wrenches: 6D force/torque by contact index
      - contact_frames: flattened contact frame matrices by contact index
      - forces: list of 8 actuator forces (N m)
      - nan_qpos: bool (if True, injects float('nan') into qpos[2])
    """
    mod = types.ModuleType("mujoco")
    mod.__version__ = "4.2.0-stub"

    geom_ids = {
        "floor": 0,
        "FL_foot": 1,
        "FR_foot": 2,
        "RL_foot": 3,
        "RR_foot": 4,
        "chassis": 5,
        "lower_box": 6,
    }
    joint_names = [f"{leg}_{j}" for leg in runner.LEGS for j in ("hip", "knee")]

    class FakeModel:
        def __init__(self):
            self.opt = types.SimpleNamespace(timestep=timestep_s)
            self.nbody = 10
            self.ngeom = len(geom_ids)
            self.nu = 8
            self.body_mass = _FakeArray([0.1172] + [0.025] * 8 + [0.0])
            self.jnt_range = _FakeArray(
                copy.deepcopy(jnt_range) if jnt_range is not None
                else [[-1.5, 1.5] for _ in range(8)]
            )
            self.actuator_forcerange = _FakeArray([[-0.177, 0.177] for _ in range(8)])
            self.actuator_gainprm = [[kp, 0.0] for kp in (1.0, 2.0) * 4]
            self.actuator_biasprm = [[0.0, -kp, -kv] for kp, kv in ((1.0, 0.03), (2.0, 0.04)) * 4]

        def joint(self, name):
            idx = joint_names.index(name)
            return types.SimpleNamespace(id=idx, qposadr=[7 + idx])

        def geom(self, key):
            geom_id = geom_ids[key] if isinstance(key, str) else key
            name = list(geom_ids)[geom_id]
            return types.SimpleNamespace(
                id=geom_id, name="" if name == "lower_box" else name, bodyid=[1],
                size=[0.003] if name.endswith("_foot") else [],
            )

        def body(self, body_id):
            return types.SimpleNamespace(name="FL_lower")

    class FakeMjModel:
        @staticmethod
        def from_xml_path(_path):
            if load_error is not None:
                raise load_error
            return FakeModel()

    class FakeMjData:
        def __init__(self, model):
            if init_force_ranges is not None:
                init_force_ranges.extend(_to_nested_list(model.actuator_forcerange))
            if init_gains is not None:
                init_gains.extend(zip(model.actuator_gainprm, model.actuator_biasprm))
            self._model = model
            self._step_idx = 0
            self.time = 0.0
            self.qpos = _FakeArray([0.0, 0.0, 0.095, 1.0, 0.0, 0.0, 0.0] + [0.0] * 8)
            self.ctrl = _FakeArray([0.0] * 8)
            self.actuator_force = _FakeArray([0.0] * 8)
            self.contact = []
            self.ncon = 0
            self._bodies = {
                f"{leg}_upper": types.SimpleNamespace(xpos=[0.0, 0.0, 0.095])
                for leg in runner.LEGS
            }
            self._sites = {
                f"{leg}_tip": types.SimpleNamespace(xpos=[0.0, 0.0, 0.0])
                for leg in runner.LEGS
            }

        def body(self, name):
            return self._bodies[name]

        def site(self, name):
            return self._sites[name]

    def mj_forward(_model, data):
        if init_ctrls is not None:
            init_ctrls.append(list(data.ctrl))
        # At the reference height the two diagonal feet are 1 mm into the floor.
        foot_z = data.qpos[2] - 0.093
        data.geom_xpos = _FakeArray([
            [0.0, 0.0, z]
            for z in (0.0, foot_z, foot_z + 0.001, foot_z + 0.001, foot_z, 0.0, 0.0)
        ])

    def mj_resetData(_model, data):
        data._step_idx = 0
        data.time = 0.0
        data.qpos = _FakeArray([0.0, 0.0, 0.095, 1.0, 0.0, 0.0, 0.0] + [0.0] * 8)
        data.ctrl = _FakeArray([0.0] * 8)
        data.actuator_force = _FakeArray([0.0] * 8)
        data.contact = []
        data.ncon = 0

    def mj_step(model, data):
        if recorded_ctrls is not None:
            recorded_ctrls.append(list(data.ctrl))
        idx = data._step_idx
        data._step_idx += 1
        data.time = round(data.time + model.opt.timestep, 12)
        entry = step_script[min(idx, len(step_script) - 1)]
        if entry.get("raise_error") is not None:
            raise entry["raise_error"]
        pos = list(entry.get("pos", [0.0, 0.0, 0.095]))
        if entry.get("nan_qpos"):
            pos[2] = float("nan")
        quat = list(entry.get("quat", [1.0, 0.0, 0.0, 0.0]))
        q_joints = list(entry.get("q_joints", list(data.ctrl)))
        data.qpos = _FakeArray(pos + quat + q_joints)
        data.actuator_force = _FakeArray(list(entry.get("forces", [0.0] * 8)))
        geom_z = entry.get("geom_z", {})
        data.geom_xpos = _FakeArray([[0.0, 0.0, geom_z.get(name, 0.0)] for name in geom_ids])
        frames = entry.get("contact_frames", {})
        identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        contacts = [
            types.SimpleNamespace(geom1=geom_ids[a], geom2=geom_ids[b],
                                  frame=_FakeArray(frames.get(i, identity)))
            for i, (a, b) in enumerate(entry.get("contacts", []))
        ]
        data.contact = contacts
        data.ncon = len(contacts)

    def mj_contactForce(_model, data, contact_id, wrench):
        entry = step_script[min(data._step_idx - 1, len(step_script) - 1)]
        wrench[:] = entry.get("contact_wrenches", {}).get(contact_id, [0.0] * 6)

    def mju_quat2Mat(rot, quat):
        w, x, y, z = [float(v) for v in quat]
        mat = [
            1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
            2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
            2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y),
        ]
        rot[:] = mat

    mod.MjModel = FakeMjModel
    mod.MjData = FakeMjData
    mod.mj_forward = mj_forward
    mod.mj_resetData = mj_resetData
    mod.mj_step = mj_step
    mod.mj_contactForce = mj_contactForce
    mod.mju_quat2Mat = mju_quat2Mat
    return mod


def _synthetic_trajectory(_duty=None, _stride_mm=None, _step_height_mm=None):
    params = {
        "steps_per_cycle": 4,
        "hip_height_mm": 95.0,
        "stride_mm": 36.0,
        "duty": 0.5,
        "knee_offset_deg": -25.0,
    }
    # 4 samples; each row has 8 servo angles + 8 foot (x, z) mm coordinates.
    rows = [
        [90.0, 65.0] * 4 + [0.0, 95.0] * 4,
        [92.0, 63.0] * 4 + [2.0, 95.0] * 4,
        [90.0, 65.0] * 4 + [0.0, 95.0] * 4,
        [88.0, 67.0] * 4 + [-2.0, 95.0] * 4,
    ]
    return params, rows


def _run_stubbed(argv, step_script, result_path, *, settle_s=0.002, cycle_s=0.004,
                 cycles=1, timestep_s=0.001, load_error=None,
                 trajectory_fn=_synthetic_trajectory, jnt_range=None,
                 recorded_ctrls=None, init_ctrls=None, init_force_ranges=None, init_gains=None):
    fake_np = _make_fake_numpy()
    fake_mj = _make_fake_mujoco(
        step_script,
        timestep_s=timestep_s,
        load_error=load_error,
        jnt_range=jnt_range,
        recorded_ctrls=recorded_ctrls,
        init_ctrls=init_ctrls,
        init_force_ranges=init_force_ranges,
        init_gains=init_gains,
    )
    buf = io.StringIO()
    with mock.patch.dict(sys.modules, {"numpy": fake_np, "mujoco": fake_mj}), \
            mock.patch.object(runner, "RESULT", result_path), \
            mock.patch.object(runner, "SETTLE_S", settle_s), \
            mock.patch.object(runner, "CYCLE_S", cycle_s), \
            mock.patch.object(runner, "CYCLES", cycles), \
            mock.patch.object(runner, "host_trajectory", trajectory_fn), \
            contextlib.redirect_stdout(buf):
        code = runner.main(argv)
    return code, buf.getvalue()


SAMPLE_SCRIPT = [
    # Step 0 (hold): upright, all 4 feet on floor, unsaturated
    {
        "pos": [0.0, 0.0, 0.095],
        "quat": _quat_about_x(0.0),
        "contacts": [("floor", "FL_foot"), ("floor", "FR_foot"),
                     ("floor", "RL_foot"), ("floor", "RR_foot")],
        "forces": [0.05] * 8,
    },
    # Step 1 (hold): slight tilt, diagonal FL+RR in contact, unsaturated
    {
        "pos": [0.001, 0.0, 0.094],
        "quat": _quat_about_x(10.0),
        "contacts": [("FL_foot", "floor"), ("RR_foot", "floor")],
        "forces": [0.10] * 8,
    },
    # Step 2 (gait start): 45 deg tilt, FR+RL in contact + non-foot floor contact, positive saturation
    {
        "pos": [0.005, -0.002, 0.088],
        "quat": _quat_about_x(45.0),
        "contacts": [("floor", "FR_foot"), ("floor", "RL_foot"), ("floor", "chassis")],
        "forces": [0.0, 0.177, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
    # Step 3: 90 deg tilt, only FL touching + non-floor contact ignored, negative saturation
    {
        "pos": [0.010, -0.010, 0.070],
        "quat": _quat_about_x(90.0),
        "contacts": [("floor", "FL_foot"), ("FR_foot", "chassis")],
        "forces": [0.0, 0.0, -0.177, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
    # Step 4: 135 deg tilt, no feet on floor, chassis on floor, unsaturated
    {
        "pos": [0.012, -0.020, 0.055],
        "quat": _quat_about_x(135.0),
        "contacts": [("floor", "chassis"), ("chassis", "floor")],
        "forces": [0.02] * 8,
    },
    # Step 5: 180 deg inverted, no feet on floor, saturated
    {
        "pos": [0.015, -0.030, 0.050],
        "quat": _quat_about_x(180.0),
        "contacts": [("floor", "chassis")],
        "forces": [0.20, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    },
]


class CliParsingTest(unittest.TestCase):
    def test_default_args_disable_timeseries(self):
        args = runner.parse_args([])
        self.assertIsNone(args.timeseries)
        self.assertFalse(args.clamp_targets)
        self.assertEqual(args.servo_limit_scale, 1.0)
        self.assertIsNone(args.duty)
        self.assertIsNone(args.stride_mm)
        self.assertIsNone(args.step_height_mm)
        self.assertIsNone(args.cycle_s)
        self.assertEqual(args.actuator_model, "pd")

    def test_actuator_model_choices_and_gain_scale_validation(self):
        for mode in ("pd", "lag"):
            self.assertEqual(runner.parse_args(["--actuator-model", mode]).actuator_model, mode)
        for flags in (["other"], ["lag", "--kp-scale", "2"], ["lag", "--kv-scale", "2"]):
            with self.subTest(flags=flags), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as exc:
                    runner.parse_args(["--actuator-model", *flags])
                self.assertEqual(exc.exception.code, 2)

    def test_duty_accepts_stance_fractions(self):
        for value in ("0.60", "0.65", "1"):
            with self.subTest(value=value):
                self.assertEqual(runner.parse_args(["--duty", value]).duty, float(value))

    def test_duty_rejects_invalid_values(self):
        for value in ("0", "-0.1", "1.01", "nan", "inf", "-inf", "bad"):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as exc:
                    runner.parse_args([f"--duty={value}"])
                self.assertEqual(exc.exception.code, 2)

    def test_gait_overrides_accept_valid_values(self):
        for flag, attr, values in (
            ("--stride-mm", "stride_mm", ("0", "30", "36.5")),
            ("--step-height-mm", "step_height_mm", ("0", "8", "14.5")),
            ("--cycle-s", "cycle_s", ("0.8", "1.6", "2.5")),
        ):
            for value in values:
                with self.subTest(flag=flag, value=value):
                    args = runner.parse_args([flag, value])
                    self.assertEqual(getattr(args, attr), float(value))
        combined = runner.parse_args([
            "--stride-mm", "30", "--step-height-mm", "8",
            "--duty", "0.70", "--cycle-s", "0.8",
        ])
        self.assertEqual(combined.stride_mm, 30.0)
        self.assertEqual(combined.step_height_mm, 8.0)
        self.assertEqual(combined.duty, 0.7)
        self.assertEqual(combined.cycle_s, 0.8)

    def test_gait_overrides_reject_invalid_values(self):
        for flag, invalid in (
            ("--stride-mm", ("-0.1", "-1", "nan", "inf", "-inf", "bad")),
            ("--step-height-mm", ("-0.1", "-1", "nan", "inf", "-inf", "bad")),
            ("--cycle-s", ("0", "-0.5", "nan", "inf", "-inf", "bad")),
        ):
            for value in invalid:
                with self.subTest(flag=flag, value=value), contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as exc:
                        runner.parse_args([f"{flag}={value}"])
                    self.assertEqual(exc.exception.code, 2)

    def test_servo_limit_scale_rejects_invalid_values(self):
        for value in ("0", "-1", "nan", "inf", "bad"):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as exc:
                    runner.parse_args(["--servo-limit-scale", value])
                self.assertEqual(exc.exception.code, 2)

    def test_timeseries_flag_parses_path(self):
        args = runner.parse_args(["--timeseries", "out/ts.jsonl"])
        self.assertEqual(args.timeseries, Path("out/ts.jsonl"))

    def test_clamp_targets_flag_enables_clamping(self):
        args = runner.parse_args(["--clamp-targets"])
        self.assertTrue(args.clamp_targets)
        self.assertIsNone(args.timeseries)

    def test_clamp_targets_and_timeseries_flags_together(self):
        args = runner.parse_args(["--clamp-targets", "--timeseries", "out/clamped.jsonl"])
        self.assertTrue(args.clamp_targets)
        self.assertEqual(args.timeseries, Path("out/clamped.jsonl"))

    def test_help_flag_runs_without_mujoco_or_numpy(self):
        proc = subprocess.run(
            [sys.executable, str(TOOL_PATH), "--help"],
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("--timeseries", proc.stdout)
        self.assertIn("--clamp-targets", proc.stdout)
        self.assertIn("--duty", proc.stdout)
        self.assertIn("--stride-mm", proc.stdout)
        self.assertIn("--step-height-mm", proc.stdout)
        self.assertIn("--cycle-s", proc.stdout)

    def test_unknown_flag_exits_with_code_2(self):
        proc = subprocess.run(
            [sys.executable, str(TOOL_PATH), "--unknown-flag"],
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertEqual(proc.returncode, 2)


class LagActuatorTest(unittest.TestCase):
    def test_explicit_pd_preserves_default_output_bytes(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            result, series = (Path(tmpdir) / name for name in ("summary.json", "steps.jsonl"))
            flags = ["--timeseries", str(series)]
            code, default_stdout = _run_stubbed(flags, SAMPLE_SCRIPT, result)
            self.assertEqual(code, 0)
            default_bytes = (result.read_bytes(), series.read_bytes())

            code, pd_stdout = _run_stubbed(
                [*flags, "--actuator-model", "pd"], SAMPLE_SCRIPT, result
            )
            self.assertEqual(code, 0)
            self.assertEqual((result.read_bytes(), series.read_bytes()), default_bytes)
            self.assertEqual(pd_stdout, default_stdout)

    @unittest.skipIf(_real_mujoco is None or _real_numpy is None,
                     "mujoco and numpy packages not installed")
    def test_lag_drives_joint_error_with_rate_and_torque_limits(self):
        # A fixed, initially matched pose. Inject position errors of both signs
        # after the first step to exercise proportional and rate-limited requests.
        params, rows = _synthetic_trajectory()
        trajectory = (params, [rows[0]])
        errors = _real_numpy.array([0.1, -0.1, 1.2, -1.2] * 2)
        expected_rate = _real_numpy.clip(errors / 0.1, -math.pi / 0.3, math.pi / 0.3)
        mj_step = _real_mujoco.mj_step
        samples = []

        def record_step(model, data):
            request = data.ctrl.copy()
            mj_step(model, data)
            if not samples:
                data.qpos[7:] = -errors
                data.qvel[:] = 0
            samples.append((request, data.actuator_force.copy(), data.qpos[7:].copy()))

        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "lag.json"
            series = Path(tmpdir) / "lag.jsonl"
            with mock.patch.object(runner, "LAG_RESULT", result), \
                    mock.patch.object(runner, "host_trajectory", return_value=trajectory), \
                    mock.patch.object(runner, "SETTLE_S", 0.001), \
                    mock.patch.object(runner, "CYCLES", 0), \
                    mock.patch.object(_real_mujoco, "mj_step", side_effect=record_step), \
                    contextlib.redirect_stdout(io.StringIO()):
                code = runner.main(["--actuator-model", "lag", "--timeseries", str(series)])
            self.assertEqual(code, 0)
            summary = json.loads(result.read_text())
            self.assertIsNone(summary["step_error"])
            self.assertEqual(summary["actuator_model"], "lag")
            self.assertEqual(summary["steps_completed"], 2)
            _real_numpy.testing.assert_allclose(samples[0][0], 0)
            request, force, joint_angles = samples[1]
            _real_numpy.testing.assert_allclose(request, expected_rate)
            _real_numpy.testing.assert_allclose(
                force, _real_numpy.clip(0.1 * expected_rate, -0.177, 0.177)
            )
            self.assertLess(float(_real_numpy.abs(joint_angles).max()), max(errors))
            self.assertAlmostEqual(summary["max_joint_tracking_error_rad"],
                                   max(float(_real_numpy.abs(sample[2]).max())
                                       for sample in samples))
            self.assertEqual(summary["fraction_steps_with_saturated_actuator"], 0.5)
            self.assertEqual([json.loads(line)["actuator_saturated"]
                              for line in series.read_text().splitlines()], [False, True])


class DutyOverrideTest(unittest.TestCase):
    def test_duty_changes_host_targets_sent_to_actuators_and_reported_duty(self):
        host_trajectory = runner.host_trajectory
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            default_ctrls = []
            override_ctrls = []
            default_result = tmp / "default.json"
            override_result = tmp / "override.json"
            timeseries = tmp / "override.jsonl"

            code, _ = _run_stubbed(
                [], SAMPLE_SCRIPT, default_result,
                trajectory_fn=host_trajectory, recorded_ctrls=default_ctrls,
            )
            self.assertEqual(code, 0)
            code, _ = _run_stubbed(
                ["--duty", "0.65", "--timeseries", str(timeseries)],
                SAMPLE_SCRIPT, override_result,
                trajectory_fn=host_trajectory, recorded_ctrls=override_ctrls,
            )
            self.assertEqual(code, 0)

            default_params = json.loads(default_result.read_text())["gait_params"]
            override_params = json.loads(override_result.read_text())["gait_params"]
            self.assertEqual(default_params["duty"], 0.5)
            self.assertEqual(override_params, dict(default_params, duty=0.65))
            self.assertEqual(len(override_ctrls), len(default_ctrls))
            self.assertNotEqual(override_ctrls[2:], default_ctrls[2:])
            self.assertEqual(len(timeseries.read_text().splitlines()), len(override_ctrls))

    def test_stride_step_height_and_cycle_overrides(self):
        host_trajectory = runner.host_trajectory
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            default_ctrls = []
            default_result = tmp / "default.json"
            code, _ = _run_stubbed(
                [], SAMPLE_SCRIPT, default_result,
                trajectory_fn=host_trajectory, recorded_ctrls=default_ctrls,
            )
            self.assertEqual(code, 0)
            default_summary = json.loads(default_result.read_text())
            default_params = default_summary["gait_params"]
            self.assertNotIn("step_height_mm", default_params)

            stride_ctrls = []
            stride_result = tmp / "stride.json"
            code, _ = _run_stubbed(
                ["--stride-mm", "30"], SAMPLE_SCRIPT, stride_result,
                trajectory_fn=host_trajectory, recorded_ctrls=stride_ctrls,
            )
            self.assertEqual(code, 0)
            stride_summary = json.loads(stride_result.read_text())
            self.assertEqual(stride_summary["gait_params"], dict(default_params, stride_mm=30.0))
            self.assertEqual(len(stride_ctrls), len(default_ctrls))
            self.assertNotEqual(stride_ctrls, default_ctrls)

            height_ctrls = []
            height_result = tmp / "height.json"
            code, _ = _run_stubbed(
                ["--step-height-mm", "8"], SAMPLE_SCRIPT, height_result,
                trajectory_fn=host_trajectory, recorded_ctrls=height_ctrls,
            )
            self.assertEqual(code, 0)
            height_summary = json.loads(height_result.read_text())
            self.assertEqual(
                height_summary["gait_params"], dict(default_params, step_height_mm=8.0)
            )
            self.assertEqual(len(height_ctrls), len(default_ctrls))
            # Step 3 is phase 0.25 (mid-swing for FR+RL), so step height changes targets there.
            self.assertNotEqual(height_ctrls[3], default_ctrls[3])

            cycle_ctrls = []
            cycle_result = tmp / "cycle.json"
            cycle_ts = tmp / "cycle.jsonl"
            code, _ = _run_stubbed(
                ["--cycle-s", "0.008", "--timeseries", str(cycle_ts)],
                SAMPLE_SCRIPT, cycle_result,
                trajectory_fn=host_trajectory, recorded_ctrls=cycle_ctrls,
            )
            self.assertEqual(code, 0)
            cycle_summary = json.loads(cycle_result.read_text())
            self.assertEqual(cycle_summary["gait_params"], default_params)
            self.assertEqual(cycle_summary["cycle_s"], 0.008)
            self.assertEqual(cycle_summary["steps_requested"], 10)
            self.assertEqual(cycle_summary["steps_completed"], 10)
            self.assertEqual(len(cycle_ctrls), 10)
            self.assertEqual(len(cycle_ts.read_text().splitlines()), 10)
            # At double cycle duration, gait step t=0.002 (index 4) hits phase 0.25,
            # matching index 3 (t=0.001) of the 0.004 s default run.
            self.assertEqual(cycle_ctrls[4], default_ctrls[3])

            combined_ctrls = []
            combined_result = tmp / "combined.json"
            combined_ts = tmp / "combined.jsonl"
            code, _ = _run_stubbed(
                [
                    "--stride-mm", "30",
                    "--step-height-mm", "8",
                    "--duty", "0.70",
                    "--cycle-s", "0.008",
                    "--timeseries", str(combined_ts),
                ],
                SAMPLE_SCRIPT, combined_result,
                trajectory_fn=host_trajectory, recorded_ctrls=combined_ctrls,
            )
            self.assertEqual(code, 0)
            combined_summary = json.loads(combined_result.read_text())
            self.assertEqual(
                combined_summary["gait_params"],
                dict(default_params, stride_mm=30.0, step_height_mm=8.0, duty=0.7),
            )
            self.assertEqual(combined_summary["cycle_s"], 0.008)
            self.assertEqual(combined_summary["steps_requested"], 10)
            self.assertEqual(len(combined_ctrls), 10)
            self.assertNotEqual(combined_ctrls, cycle_ctrls)
            self.assertEqual(len(combined_ts.read_text().splitlines()), 10)

    def test_explicit_default_cycle_s_preserves_output_bytes(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "result.json"
            timeseries = Path(tmpdir) / "run.jsonl"
            flags = ["--timeseries", str(timeseries)]
            code, stdout = _run_stubbed(flags, SAMPLE_SCRIPT, result)
            self.assertEqual(code, 0)
            baseline = (result.read_bytes(), timeseries.read_bytes(), stdout)

            code, stdout = _run_stubbed(
                [*flags, "--cycle-s", "0.004"], SAMPLE_SCRIPT, result
            )
            self.assertEqual(code, 0)
            self.assertEqual((result.read_bytes(), timeseries.read_bytes(), stdout), baseline)


class ServoLimitScaleTest(unittest.TestCase):
    def test_explicit_unit_scale_is_byte_identical_to_default(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "result.json"
            timeseries = Path(tmpdir) / "run.jsonl"
            args = ["--timeseries", str(timeseries)]
            code, stdout = _run_stubbed(args, SAMPLE_SCRIPT, result)
            self.assertEqual(code, 0)
            baseline = (result.read_bytes(), timeseries.read_bytes(), stdout)

            code, stdout = _run_stubbed(
                args + ["--servo-limit-scale", "1.0"], SAMPLE_SCRIPT, result
            )
            self.assertEqual(code, 0)
            self.assertEqual((result.read_bytes(), timeseries.read_bytes(), stdout), baseline)

    def test_scaled_force_bounds_and_saturation_use_dynamics_effort_limit(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            dynamics = Path(tmpdir) / "dynamics.json"
            dynamics.write_text('{"servo_effort_limit": {"value": 0.2}}\n')
            result = Path(tmpdir) / "result.json"
            timeseries = Path(tmpdir) / "run.jsonl"
            script = [{"forces": [force] * 8} for force in (0.177, 0.399, -0.4, 0.4)]
            force_ranges = []
            with mock.patch.object(runner, "DYNAMICS", dynamics):
                code, _ = _run_stubbed(
                    ["--servo-limit-scale", "2.0", "--timeseries", str(timeseries)],
                    script, result, settle_s=0, init_force_ranges=force_ranges,
                )

            self.assertEqual(code, 0)
            self.assertEqual(force_ranges, [[-0.4, 0.4]] * 8)
            summary = json.loads(result.read_text())
            self.assertEqual(summary["fraction_steps_with_saturated_actuator"], 0.5)
            rows = [json.loads(line) for line in timeseries.read_text().splitlines()]
            self.assertEqual([row["actuator_saturated"] for row in rows], [False, False, True, True])


class ActuatorGainScaleTest(unittest.TestCase):
    def test_rejects_nonpositive_and_nonfinite_scales(self):
        for flag in ("--kp-scale", "--kv-scale"):
            for value in ("0", "-1", "nan", "inf", "bad"):
                stderr = io.StringIO()
                with self.subTest(flag=flag, value=value), contextlib.redirect_stderr(stderr):
                    with self.assertRaises(SystemExit) as exc:
                        runner.parse_args([flag, value])
                    self.assertEqual(exc.exception.code, 2)
                    self.assertIn(f"argument {flag}:", stderr.getvalue())

    def test_unit_scales_preserve_summary_timeseries_and_stdout_bytes(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "result.json"
            timeseries = Path(tmpdir) / "run.jsonl"
            args = ["--timeseries", str(timeseries)]
            code, stdout = _run_stubbed(args, SAMPLE_SCRIPT, result)
            self.assertEqual(code, 0)
            baseline = (result.read_bytes(), timeseries.read_bytes(), stdout)

            code, stdout = _run_stubbed(
                args + ["--kp-scale", "1.0", "--kv-scale", "1.0"], SAMPLE_SCRIPT, result
            )
            self.assertEqual(code, 0)
            self.assertEqual((result.read_bytes(), timeseries.read_bytes(), stdout), baseline)

    def test_scales_loaded_gains_before_data_initialization(self):
        cases = [(["--kp-scale", "5"], 5.0, 1.0),
                 (["--kv-scale", "10"], 1.0, 10.0),
                 (["--kp-scale", "5", "--kv-scale", "10"], 5.0, 10.0)]
        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "result.json"
            for args, kp_scale, kv_scale in cases:
                with self.subTest(args=args):
                    gains, force_ranges = [], []
                    code, _ = _run_stubbed(args, SAMPLE_SCRIPT, result,
                                           init_gains=gains, init_force_ranges=force_ranges)
                    self.assertEqual(code, 0)
                    self.assertEqual(gains, [([kp * kp_scale, 0.0],
                                              [0.0, -kp * kp_scale, -kv * kv_scale])
                                             for kp, kv in ((1.0, 0.03), (2.0, 0.04)) * 4])
                    self.assertEqual(force_ranges, [[-0.177, 0.177]] * 8)
                    summary = json.loads(result.read_text())
                    self.assertEqual(summary["gain_scales"], {"kp": kp_scale, "kv": kv_scale})

    def test_rejects_overflow_when_scaling_model_gains(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            result = Path(tmpdir) / "result.json"
            code, _ = _run_stubbed(["--kp-scale", "1e308"], SAMPLE_SCRIPT, result)
            self.assertEqual(code, 1)
            summary = json.loads(result.read_text())
            self.assertFalse(summary["loads"])
            self.assertIn("scaled actuator gains must be finite", summary["error"])


class TimeseriesOutputTest(unittest.TestCase):
    def test_timeseries_preserves_summary_output(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_default = tmp / "default_result.json"
            res_with_ts = tmp / "with_ts_result.json"
            ts_path = tmp / "nested" / "run.jsonl"

            code_default, out_default = _run_stubbed([], SAMPLE_SCRIPT, res_default)
            files_after_default = sorted(p.name for p in tmp.iterdir())
            self.assertEqual(files_after_default, ["default_result.json"])

            code_ts, out_ts = _run_stubbed(
                ["--timeseries", str(ts_path)], SAMPLE_SCRIPT, res_with_ts
            )

            self.assertEqual(code_default, 0)
            self.assertEqual(code_ts, 0)
            self.assertEqual(res_default.read_bytes(), res_with_ts.read_bytes())
            self.assertEqual(out_default, out_ts)

            # Existing result JSON key set and key order must match committed file.
            committed_keys = list(json.loads(RECORDED_RESULT.read_text(encoding="utf-8")).keys())
            actual_result = json.loads(res_default.read_text(encoding="utf-8"))
            self.assertEqual(list(actual_result.keys()), committed_keys)
            self.assertAlmostEqual(actual_result["initial_height_offset_m"], 0.001, places=12)
            self.assertTrue(ts_path.is_file())

    def test_timeseries_jsonl_records_and_aggregate_consistency(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "steps.jsonl"

            code, _ = _run_stubbed(
                ["--timeseries", str(ts_path)], SAMPLE_SCRIPT, res_path
            )
            self.assertEqual(code, 0)

            result = json.loads(res_path.read_text(encoding="utf-8"))
            lines = ts_path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), len(SAMPLE_SCRIPT))
            self.assertEqual(len(lines), result["steps_completed"])

            records = [json.loads(line) for line in lines]
            expected_keys = [
                "step",
                "time_s",
                "base_height_m",
                "tilt_deg",
                "foot_contact",
                "actuator_saturated",
                "foot_clearance_m",
                "foot_contact_force_n",
                "non_foot_floor_contact",
                "non_foot_floor_contact_geoms",
            ]
            expected_tilts = [0.0, 10.0, 45.0, 90.0, 135.0, 180.0]
            expected_heights = [0.095, 0.094, 0.088, 0.070, 0.055, 0.050]
            expected_contacts = [
                {"FL": True, "FR": True, "RL": True, "RR": True},
                {"FL": True, "FR": False, "RL": False, "RR": True},
                {"FL": False, "FR": True, "RL": True, "RR": False},
                {"FL": True, "FR": False, "RL": False, "RR": False},
                {"FL": False, "FR": False, "RL": False, "RR": False},
                {"FL": False, "FR": False, "RL": False, "RR": False},
            ]
            expected_sat = [False, False, True, True, False, True]

            for idx, rec in enumerate(records):
                self.assertEqual(list(rec.keys()), expected_keys)
                self.assertIs(type(rec["step"]), int)
                self.assertEqual(rec["step"], idx)
                self.assertIs(type(rec["time_s"]), float)
                self.assertAlmostEqual(rec["time_s"], (idx + 1) * 0.001, places=12)
                self.assertIs(type(rec["base_height_m"]), float)
                self.assertAlmostEqual(rec["base_height_m"], expected_heights[idx], places=12)
                self.assertIs(type(rec["tilt_deg"]), float)
                self.assertAlmostEqual(rec["tilt_deg"], expected_tilts[idx], places=9)
                self.assertEqual(list(rec["foot_contact"].keys()), runner.LEGS)
                for leg in runner.LEGS:
                    self.assertIs(type(rec["foot_contact"][leg]), bool)
                self.assertEqual(rec["foot_contact"], expected_contacts[idx])
                self.assertIs(type(rec["actuator_saturated"]), bool)
                self.assertEqual(rec["actuator_saturated"], expected_sat[idx])

            # Cross-check per-step JSONL against summary JSON aggregates.
            n = len(records)
            self.assertAlmostEqual(
                records[-1]["base_height_m"], result["final_base_height_m"], places=12
            )
            self.assertAlmostEqual(
                records[-1]["tilt_deg"], result["final_tilt_deg"], places=12
            )
            for leg in runner.LEGS:
                frac = sum(1 for r in records if r["foot_contact"][leg]) / n
                self.assertAlmostEqual(
                    frac, result["foot_contact_fraction_per_leg"][leg], places=12
                )
            counts = [sum(r["foot_contact"].values()) for r in records]
            self.assertAlmostEqual(sum(counts) / n, result["foot_contact_count_mean"], places=12)
            self.assertEqual(min(counts), result["foot_contact_count_min"])
            self.assertEqual(max(counts), result["foot_contact_count_max"])
            sat_frac = sum(1 for r in records if r["actuator_saturated"]) / n
            self.assertAlmostEqual(
                sat_frac, result["fraction_steps_with_saturated_actuator"], places=12
            )

    def test_clearance_and_floor_forces_are_independent_per_step(self):
        script = [
            {
                "geom_z": {"floor": 0.125, "FL_foot": 0.140625, "FR_foot": 0.125,
                           "RL_foot": 0.109375, "RR_foot": 0.15625},
                "contacts": [("floor", "FL_foot"), ("FL_foot", "floor"),
                             ("FR_foot", "chassis")],
                "contact_wrenches": {0: [3, 4, 0, 30, 40, 0], 1: [2, 0, 4, 0, 0, 0],
                                     2: [100, 0, 0, 0, 0, 0]},
                "contact_frames": {1: [-1, 0, 0, 0, 0, 1, 0, 1, 0]},
            },
            {
                "contacts": [("chassis", "floor"), ("floor", "RR_foot"),
                             ("floor", "lower_box"), ("lower_box", "floor")],
                "contact_wrenches": {0: [100, 0, 0, 0, 0, 0], 1: [0, 3, 4, 0, 0, 0]},
            },
            {},
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            ts_path = tmp / "steps.jsonl"
            code, _ = _run_stubbed(["--timeseries", str(ts_path)], script, tmp / "result.json",
                                   settle_s=0.0, cycle_s=0.003)
            self.assertEqual(code, 0)
            first, second, third = [json.loads(line) for line in ts_path.read_text().splitlines()]
            result = json.loads((tmp / "result.json").read_text())

        self.assertEqual(first["foot_clearance_m"],
                         {"FL": 0.015625, "FR": 0.0, "RL": -0.015625, "RR": 0.03125})
        self.assertFalse(first["foot_contact"]["RL"])
        self.assertEqual(first["foot_contact_force_n"],
                         {"FL": 5.0, "FR": 0.0, "RL": 0.0, "RR": 0.0})
        self.assertEqual(second["foot_contact_force_n"],
                         {"FL": 0.0, "FR": 0.0, "RL": 0.0, "RR": 5.0})
        self.assertEqual(third["foot_contact_force_n"], dict.fromkeys(runner.LEGS, 0.0))
        for record, expected in zip((first, second, third), (False, True, False)):
            self.assertIs(record["non_foot_floor_contact"], expected)
        self.assertEqual(first["non_foot_floor_contact_geoms"], [])
        self.assertEqual(second["non_foot_floor_contact_geoms"], ["FL_lower/geom#6", "chassis"])
        self.assertEqual(third["non_foot_floor_contact_geoms"], [])
        self.assertEqual(result["non_foot_floor_contact_points_summed_over_steps"], 3)

    def test_load_failure_does_not_create_timeseries_file(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "should_not_exist.jsonl"

            code, out = _run_stubbed(
                ["--timeseries", str(ts_path)],
                SAMPLE_SCRIPT,
                res_path,
                load_error=RuntimeError("bad xml"),
            )
            self.assertEqual(code, 1)
            self.assertIn("model failed to load:", out)
            self.assertFalse(ts_path.exists())
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertFalse(result["loads"])
            self.assertIn("RuntimeError", result["error"])

    def test_nan_state_stops_before_emitting_non_finite_record(self):
        script_with_nan = [
            SAMPLE_SCRIPT[0],
            SAMPLE_SCRIPT[1],
            {**SAMPLE_SCRIPT[2], "nan_qpos": True},
            SAMPLE_SCRIPT[3],
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "nan_run.jsonl"

            code, _ = _run_stubbed(
                ["--timeseries", str(ts_path)],
                script_with_nan,
                res_path,
                settle_s=0.002,
                cycle_s=0.002,
                cycles=1,
            )
            self.assertEqual(code, 0)
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertTrue(result["nan_or_inf_state"])
            self.assertEqual(result["steps_completed"], 3)

            lines = ts_path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 2)
            records = [json.loads(line) for line in lines]
            self.assertEqual([r["step"] for r in records], [0, 1])
            for rec in records:
                self.assertTrue(math.isfinite(rec["base_height_m"]))
                self.assertTrue(math.isfinite(rec["tilt_deg"]))

    def test_step_exception_records_prior_steps_and_closes_file(self):
        script_with_error = [
            SAMPLE_SCRIPT[0],
            SAMPLE_SCRIPT[1],
            {**SAMPLE_SCRIPT[2], "raise_error": RuntimeError("step boom")},
            SAMPLE_SCRIPT[3],
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "err_run.jsonl"

            code, _ = _run_stubbed(
                ["--timeseries", str(ts_path)],
                script_with_error,
                res_path,
                settle_s=0.002,
                cycle_s=0.002,
                cycles=1,
            )
            self.assertEqual(code, 0)
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertIn("step boom", result["step_error"])
            self.assertEqual(result["steps_completed"], 2)

            lines = ts_path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), 2)
            self.assertEqual([json.loads(line)["step"] for line in lines], [0, 1])

    def test_same_path_as_summary_rejected_before_opening_files(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            sentinel = '{"sentinel": true}\n'
            res_path.write_text(sentinel, encoding="utf-8")
            link_to_existing = tmp / "alias.json"
            link_to_existing.symlink_to(res_path)

            for ts_arg in (res_path, link_to_existing):
                out_buf = io.StringIO()
                err_buf = io.StringIO()
                with mock.patch.object(runner, "RESULT", res_path), \
                        mock.patch.object(
                            runner,
                            "host_trajectory",
                            side_effect=AssertionError("should reject before running"),
                        ), \
                        contextlib.redirect_stdout(out_buf), \
                        contextlib.redirect_stderr(err_buf):
                    code = runner.main(["--timeseries", str(ts_arg)])
                self.assertNotEqual(code, 0)
                self.assertEqual(out_buf.getvalue(), "")
                self.assertIn("--timeseries", err_buf.getvalue())
                self.assertEqual(res_path.read_text(encoding="utf-8"), sentinel)

            # Non-existent summary target reached via '..' or dangling symlink.
            missing_res = tmp / "missing_result.json"
            dotdot_alias = tmp / "nonexistent_sub" / ".." / "missing_result.json"
            dangling_link = tmp / "dangling.json"
            dangling_link.symlink_to(missing_res)

            for ts_arg in (dotdot_alias, dangling_link):
                out_buf = io.StringIO()
                err_buf = io.StringIO()
                with mock.patch.object(runner, "RESULT", missing_res), \
                        mock.patch.object(
                            runner,
                            "host_trajectory",
                            side_effect=AssertionError("should reject before running"),
                        ), \
                        contextlib.redirect_stdout(out_buf), \
                        contextlib.redirect_stderr(err_buf):
                    code = runner.main(["--timeseries", str(ts_arg)])
                self.assertNotEqual(code, 0)
                self.assertEqual(out_buf.getvalue(), "")
                self.assertIn("--timeseries", err_buf.getvalue())
                self.assertFalse(missing_res.exists())
                self.assertFalse((tmp / "nonexistent_sub").exists())

    def test_timeseries_write_failure_completes_simulation_and_writes_summary(self):
        class FailingWriter:
            def __init__(self):
                self.write_calls = 0
                self.closed = False

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                self.close()

            def write(self, _text):
                self.write_calls += 1
                if self.write_calls >= 3:
                    raise OSError("disk full")
                return len(_text)

            def close(self):
                self.closed = True
                raise OSError("flush failed on close")

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_baseline = tmp / "baseline.json"
            res_path = tmp / "result.json"
            ts_path = tmp / "failing.jsonl"

            base_code, _ = _run_stubbed([], SAMPLE_SCRIPT, res_baseline)
            self.assertEqual(base_code, 0)

            writer = FailingWriter()
            real_open = Path.open

            def patched_open(path_self, *args, **kwargs):
                if path_self == ts_path:
                    return writer
                return real_open(path_self, *args, **kwargs)

            err_buf = io.StringIO()
            with mock.patch.object(Path, "open", patched_open), \
                    contextlib.redirect_stderr(err_buf):
                code, _ = _run_stubbed(
                    ["--timeseries", str(ts_path)], SAMPLE_SCRIPT, res_path
                )

            self.assertNotEqual(code, 0)
            self.assertIn("disk full", err_buf.getvalue())
            self.assertTrue(res_path.is_file())
            self.assertEqual(res_path.read_bytes(), res_baseline.read_bytes())
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertEqual(result["steps_completed"], len(SAMPLE_SCRIPT))
            self.assertIsNone(result["step_error"])
            self.assertEqual(writer.write_calls, 3)
            self.assertTrue(writer.closed)

    def test_timeseries_close_failure_preserves_summary_and_exits_nonzero(self):
        class FailingCloseWriter:
            def __init__(self):
                self.write_calls = 0
                self.closed = False

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                self.close()

            def write(self, text):
                self.write_calls += 1
                return len(text)

            def close(self):
                self.closed = True
                raise OSError("close flush failed")

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "close_fail.jsonl"

            writer = FailingCloseWriter()
            real_open = Path.open

            def patched_open(path_self, *args, **kwargs):
                if path_self == ts_path:
                    return writer
                return real_open(path_self, *args, **kwargs)

            err_buf = io.StringIO()
            with mock.patch.object(Path, "open", patched_open), \
                    contextlib.redirect_stderr(err_buf):
                code, _ = _run_stubbed(
                    ["--timeseries", str(ts_path)], SAMPLE_SCRIPT, res_path
                )

            self.assertNotEqual(code, 0)
            self.assertIn("close flush failed", err_buf.getvalue())
            self.assertTrue(res_path.is_file())
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertEqual(result["steps_completed"], len(SAMPLE_SCRIPT))
            self.assertIsNone(result["step_error"])
            self.assertEqual(writer.write_calls, len(SAMPLE_SCRIPT))
            self.assertTrue(writer.closed)

    @unittest.skipUnless(Path("/dev/full").exists(), "/dev/full not available")
    def test_timeseries_dev_full_completes_simulation_and_writes_summary(self):
        cases = [
            # Short run: writes buffer in memory and fail on close().
            ("close_flush", 0.002, 0.004, len(SAMPLE_SCRIPT)),
            # Longer run (>8 KiB): write() fails mid-run and close() also fails.
            ("mid_run_write", 0.002, 0.118, 120),
        ]
        for label, settle_s, cycle_s, expected_steps in cases:
            with self.subTest(label=label), tempfile.TemporaryDirectory() as tmpdir:
                res_path = Path(tmpdir) / "result.json"
                err_buf = io.StringIO()
                with contextlib.redirect_stderr(err_buf):
                    code, _ = _run_stubbed(
                        ["--timeseries", "/dev/full"],
                        SAMPLE_SCRIPT,
                        res_path,
                        settle_s=settle_s,
                        cycle_s=cycle_s,
                        cycles=1,
                        timestep_s=0.001,
                    )
                self.assertNotEqual(code, 0)
                self.assertIn("/dev/full", err_buf.getvalue())
                self.assertTrue(res_path.is_file())
                result = json.loads(res_path.read_text(encoding="utf-8"))
                self.assertEqual(result["steps_completed"], expected_steps)
                self.assertIsNone(result["step_error"])

    @unittest.skipIf(_real_mujoco is None or _real_numpy is None,
                     "mujoco and numpy packages not installed")
    def test_short_real_mujoco_run_places_row_zero_feet_at_floor(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "real.jsonl"
            buf = io.StringIO()
            with mock.patch.object(runner, "RESULT", res_path), \
                    mock.patch.object(runner, "SETTLE_S", 0.001), \
                    mock.patch.object(runner, "CYCLE_S", 0.001), \
                    mock.patch.object(runner, "CYCLES", 1), \
                    contextlib.redirect_stdout(buf):
                code = runner.main(["--timeseries", str(ts_path)])
            self.assertEqual(code, 0)
            result = json.loads(res_path.read_text(encoding="utf-8"))
            lines = ts_path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), result["steps_completed"])
            records = [json.loads(line) for line in lines]
            self.assertEqual([r["step"] for r in records], list(range(len(records))))
            # Step 0 records the spawn pose's geom positions before integration.
            model = _real_mujoco.MjModel.from_xml_path(str(runner.MJCF))
            lowest_bottom = min(
                records[0]["foot_clearance_m"][leg] - model.geom(f"{leg}_foot").size[0]
                for leg in runner.LEGS
            )
            self.assertAlmostEqual(lowest_bottom, 0.0, places=12)
            self.assertAlmostEqual(result["initial_height_offset_m"], 0.000588354, places=9)
            self.assertAlmostEqual(
                records[-1]["base_height_m"], result["final_base_height_m"], places=12
            )
            self.assertAlmostEqual(
                records[-1]["tilt_deg"], result["final_tilt_deg"], places=12
            )


def _out_of_range_trajectory(_duty=None, _stride_mm=None, _step_height_mm=None):
    params = {
        "steps_per_cycle": 4,
        "hip_height_mm": 95.0,
        "stride_mm": 36.0,
        "duty": 0.5,
        "knee_offset_deg": -25.0,
    }
    # Joint angle = radians(servo - [90, 65]*4).
    # With limits [-0.2, 0.2] on hips and [-0.15, 0.25] on knees:
    # row 0: hip -0.3 rad (below lo -0.2), knee 0.0 rad (in range)
    # row 1: hip +0.3 rad (above hi +0.2), knee +0.4 rad (above hi +0.25)
    # row 2: hip  0.0 rad (in range),      knee  0.1 rad (in range)
    # row 3: hip -0.1 rad (in range),      knee -0.3 rad (below lo -0.15)
    deg = math.degrees
    rows = [
        [90.0 + deg(-0.3), 65.0 + deg(0.0)] * 4 + [0.0, 95.0] * 4,
        [90.0 + deg(0.3), 65.0 + deg(0.4)] * 4 + [2.0, 95.0] * 4,
        [90.0 + deg(0.0), 65.0 + deg(0.1)] * 4 + [0.0, 95.0] * 4,
        [90.0 + deg(-0.1), 65.0 + deg(-0.3)] * 4 + [-2.0, 95.0] * 4,
    ]
    return params, rows


class ClampTargetsTest(unittest.TestCase):
    def test_clamp_joint_targets_helper_bounds(self):
        fake_np = _make_fake_numpy()
        limits = fake_np.array([[-0.5, 0.2], [0.1, 1.0], [-1.0, -0.2], [0.0, 0.0]])
        raw = fake_np.array([-0.8, 1.5, -0.5, 0.0])
        clamped = list(runner.clamp_joint_targets(fake_np, raw, limits))
        self.assertEqual(clamped, [-0.5, 1.0, -0.5, 0.0])

    def test_clamping_limits_every_commanded_target_and_preserves_schema(self):
        jnt_range = [[-0.2, 0.2], [-0.15, 0.25]] * 4
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_default = tmp / "default.json"
            res_clamped = tmp / "clamped.json"
            ts_clamped = tmp / "clamped.jsonl"

            default_ctrls = []
            default_init = []
            code_def, out_def = _run_stubbed(
                [],
                SAMPLE_SCRIPT,
                res_default,
                trajectory_fn=_out_of_range_trajectory,
                jnt_range=jnt_range,
                recorded_ctrls=default_ctrls,
                init_ctrls=default_init,
            )

            clamped_ctrls = []
            clamped_init = []
            code_clp, out_clp = _run_stubbed(
                ["--clamp-targets", "--timeseries", str(ts_clamped)],
                SAMPLE_SCRIPT,
                res_clamped,
                trajectory_fn=_out_of_range_trajectory,
                jnt_range=jnt_range,
                recorded_ctrls=clamped_ctrls,
                init_ctrls=clamped_init,
            )

            self.assertEqual(code_def, 0)
            self.assertEqual(code_clp, 0)

            # Default run must send unclamped out-of-range targets and print no clamp note.
            self.assertNotIn("clamp_targets:", out_def)
            self.assertAlmostEqual(default_ctrls[0][0], -0.3, places=12)
            self.assertAlmostEqual(default_ctrls[3][0], 0.3, places=12)
            self.assertAlmostEqual(default_ctrls[3][1], 0.4, places=12)
            self.assertAlmostEqual(default_ctrls[5][1], -0.3, places=12)
            # Second mj_forward call is after mj_resetData (the initial actuator ctrl).
            self.assertAlmostEqual(default_init[1][0], -0.3, places=12)

            # Clamped run must clamp initial ctrl and every stepped ctrl to [lo, hi].
            self.assertAlmostEqual(clamped_init[1][0], -0.2, places=12)
            self.assertEqual(len(clamped_ctrls), len(SAMPLE_SCRIPT))
            for step_ctrl in clamped_ctrls:
                for val, (lo, hi) in zip(step_ctrl, jnt_range):
                    self.assertGreaterEqual(val, lo - 1e-12)
                    self.assertLessEqual(val, hi + 1e-12)

            # Check exact expected clamped and unchanged values across steps.
            # Steps 0, 1 (hold) and step 2 (gait t=0): row 0 -> hip -0.3 -> -0.2, knee 0.0 unchanged.
            for s in (0, 1, 2):
                self.assertAlmostEqual(clamped_ctrls[s][0], -0.2, places=12)
                self.assertAlmostEqual(clamped_ctrls[s][1], 0.0, places=12)
            # Step 3 (row 1): hip +0.3 -> +0.2, knee +0.4 -> +0.25.
            self.assertAlmostEqual(clamped_ctrls[3][0], 0.2, places=12)
            self.assertAlmostEqual(clamped_ctrls[3][1], 0.25, places=12)
            # Step 4 (row 2): hip 0.0, knee 0.1 -> both in-range, untouched.
            self.assertAlmostEqual(clamped_ctrls[4][0], 0.0, places=12)
            self.assertAlmostEqual(clamped_ctrls[4][1], 0.1, places=12)
            # Step 5 (row 3): hip -0.1 unchanged, knee -0.3 -> -0.15.
            self.assertAlmostEqual(clamped_ctrls[5][0], -0.1, places=12)
            self.assertAlmostEqual(clamped_ctrls[5][1], -0.15, places=12)

            # Result JSON schema gains no new fields in either variant.
            committed_keys = list(json.loads(RECORDED_RESULT.read_text(encoding="utf-8")).keys())
            res_def_data = json.loads(res_default.read_text(encoding="utf-8"))
            res_clp_data = json.loads(res_clamped.read_text(encoding="utf-8"))
            self.assertEqual(list(res_def_data.keys()), committed_keys)
            self.assertEqual(list(res_clp_data.keys()), committed_keys)
            self.assertTrue(res_def_data["targets_outside_joint_range"])
            self.assertTrue(res_clp_data["targets_outside_joint_range"])

            # Clamp-specific reporting goes to stdout (not result JSON).
            self.assertIn("clamp_targets: enabled", out_clp)
            # 5 of 6 steps had out-of-range targets (steps 0, 1, 2, 3, 5; step 4 was in-range).
            self.assertIn("clamped_steps=5/6", out_clp)
            # Clamped joint commands: 4 (s0) + 4 (s1) + 4 (s2) + 8 (s3) + 0 (s4) + 4 (s5) = 24.
            self.assertIn("clamped_joint_commands=24", out_clp)
            # Max delta is 0.4 - 0.25 = 0.15 rad on knees at step 3.
            self.assertIn("max_clamp_delta_rad=0.15", out_clp)
            self.assertEqual(len(ts_clamped.read_text(encoding="utf-8").splitlines()), 6)

    def test_clamping_is_noop_for_in_range_targets(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_default = tmp / "default.json"
            res_clamped = tmp / "clamped.json"

            default_ctrls = []
            clamped_ctrls = []
            code_def, _ = _run_stubbed(
                [], SAMPLE_SCRIPT, res_default, recorded_ctrls=default_ctrls
            )
            code_clp, out_clp = _run_stubbed(
                ["--clamp-targets"], SAMPLE_SCRIPT, res_clamped, recorded_ctrls=clamped_ctrls
            )

            self.assertEqual(code_def, 0)
            self.assertEqual(code_clp, 0)
            self.assertEqual(default_ctrls, clamped_ctrls)
            self.assertEqual(res_default.read_bytes(), res_clamped.read_bytes())
            self.assertIn("clamp_targets: enabled, clamped_steps=0/6", out_clp)
            self.assertIn("clamped_joint_commands=0", out_clp)
            self.assertIn("max_clamp_delta_rad=0", out_clp)

    def test_clamping_interpolated_steps_and_nan_exclusion(self):
        jnt_range = [[-0.2, 0.2], [-0.15, 0.25]] * 4
        # cycle_s=0.008 with 4 samples at timestep=0.001 yields half-step
        # interpolation (f=0.5) on odd gait steps.
        # Row 0 hip=-0.3 (below -0.2), Row 1 hip=+0.3 (above +0.2):
        # midpoint at f=0.5 has hip=0.0 (in-range, must not be distorted) and
        # knee=0.2 (in-range).
        # Step 4 (gait step 3 -> row 1.5, f=0.5 between row 1 and row 2):
        # hip=+0.15 (in-range), knee=+0.25 (on boundary).
        # Step 5 has nan_qpos=True and must not increment clamped_steps.
        script = [
            SAMPLE_SCRIPT[0],  # s=0 (hold, row 0: hip -0.3 -> clamped)
            SAMPLE_SCRIPT[1],  # s=1 (gait t=0.000, row 0: hip -0.3 -> clamped)
            SAMPLE_SCRIPT[2],  # s=2 (gait t=0.001, row 0.5: hip 0.0, knee 0.2 -> in-range!)
            SAMPLE_SCRIPT[3],  # s=3 (gait t=0.002, row 1: hip +0.3, knee +0.4 -> clamped)
            SAMPLE_SCRIPT[4],  # s=4 (gait t=0.003, row 1.5: hip +0.15, knee +0.25 -> in-range)
            {**SAMPLE_SCRIPT[5], "nan_qpos": True},  # s=5 (gait t=0.004, row 2 -> NaN)
        ]
        with tempfile.TemporaryDirectory() as tmpdir:
            res_path = Path(tmpdir) / "interp_clamped.json"
            recorded = []
            code, out = _run_stubbed(
                ["--clamp-targets"],
                script,
                res_path,
                settle_s=0.001,
                cycle_s=0.008,
                cycles=1,
                timestep_s=0.001,
                trajectory_fn=_out_of_range_trajectory,
                jnt_range=jnt_range,
                recorded_ctrls=recorded,
            )
            self.assertEqual(code, 0)
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertTrue(result["nan_or_inf_state"])
            self.assertEqual(result["steps_completed"], 6)
            # Midpoint s=2 between out-of-range row 0 and row 1 is in-range (0.0, 0.2).
            self.assertAlmostEqual(recorded[2][0], 0.0, places=12)
            self.assertAlmostEqual(recorded[2][1], 0.2, places=12)
            # Finite steps are s=0..4 (5 steps); clamped steps are s=0, s=1, s=3 (3 steps).
            self.assertIn("clamp_targets: enabled, clamped_steps=3/5", out)
            self.assertIn("clamped_joint_commands=16", out)

    @unittest.skipIf(_real_mujoco is None or _real_numpy is None,
                     "mujoco and numpy packages not installed")
    def test_short_real_mujoco_run_with_clamp_targets(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            res_path = tmp / "result.json"
            ts_path = tmp / "clamped_real.jsonl"
            buf = io.StringIO()
            with mock.patch.object(runner, "RESULT", res_path), \
                    mock.patch.object(runner, "SETTLE_S", 0.001), \
                    mock.patch.object(runner, "CYCLE_S", 0.001), \
                    mock.patch.object(runner, "CYCLES", 1), \
                    mock.patch.object(runner, "host_trajectory", _out_of_range_trajectory), \
                    contextlib.redirect_stdout(buf):
                code = runner.main(["--clamp-targets", "--timeseries", str(ts_path)])
            self.assertEqual(code, 0)
            committed_keys = list(json.loads(RECORDED_RESULT.read_text(encoding="utf-8")).keys())
            result = json.loads(res_path.read_text(encoding="utf-8"))
            self.assertEqual(list(result.keys()), committed_keys)
            self.assertIn("clamp_targets: enabled", buf.getvalue())
            self.assertEqual(
                len(ts_path.read_text(encoding="utf-8").splitlines()),
                result["steps_completed"],
            )


if __name__ == "__main__":
    unittest.main()
