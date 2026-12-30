"""Gymnasium environment on the generated mini-quadruped MJCF.

Spaces, reward, reset and termination are fixed by
docs/RL_GAIT_PREREGISTRATION.md. Simulation only; the actuator parameters
come from the MJCF and are assumptions.
"""

from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "simulation" / "mini_quadruped.xml"

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = tuple(f"{leg}_{j}" for leg in LEGS for j in ("hip", "knee"))
Q_NEUTRAL = np.array([-0.584097, 1.061572] * 4)   # host gait, zero stride
ACTION_SCALE = 0.3          # rad
CONTROL_DT = 0.02           # s
EPISODE_STEPS = 500
RESET_NOISE = 0.05          # rad
FALL_TILT_DEG = 45.0
FALL_HEIGHT = 0.05          # m
FORCE_CAP = 0.177           # N m, assumed servo cap (also in the MJCF)
OBS_DIM = 38

W_FORWARD, VX_CLIP = 5.0, 0.2
W_ALIVE = 0.1
W_SUPPORT = 0.1
W_DRAG = 1.0
W_LATERAL = 1.0
W_YAW = 0.1
W_ACTION_RATE = 0.01
W_EFFORT = 0.05
W_FALL = 5.0


_INSTABILITY_WARNINGS = (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL,
                         mujoco.mjtWarning.mjWARN_BADQACC)


class QuadrupedEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    def __init__(self, mjcf=MJCF, episode_steps=EPISODE_STEPS, render_mode=None,
                 integrator="implicitfast"):
        """integrator: "implicitfast" (default; the registered setup since the
        2026-12-30 amendment), "euler" (diagnostics only), "implicit", or None to keep
        whatever the MJCF specifies (Euler)."""
        self.model = mujoco.MjModel.from_xml_path(str(mjcf))
        if integrator is not None:
            self.model.opt.integrator = getattr(mujoco.mjtIntegrator,
                                                f"mjINT_{integrator.upper()}")
        self.data = mujoco.MjData(self.model)
        self.episode_steps = episode_steps
        self.render_mode = render_mode
        self._renderer = None
        self.n_substeps = int(round(CONTROL_DT / self.model.opt.timestep))

        jid = [self.model.joint(n).id for n in JOINTS]
        self._qadr = self.model.jnt_qposadr[jid]
        self._dadr = self.model.jnt_dofadr[jid]
        self._lo, self._hi = self.model.jnt_range[jid].T
        self._feet = [self.model.geom(f"{leg}_foot").id for leg in LEGS]
        self._floor = self.model.geom("floor").id
        self._base = self.model.body("base_link").id
        self._force_cap = self.model.actuator_forcerange[:, 1].copy()

        self.action_space = gym.spaces.Box(-1.0, 1.0, (8,), np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (OBS_DIM,), np.float32)
        self._prev_action = np.zeros(8)
        self._steps = 0
        self._contacts = np.zeros(4)
        self._non_foot = False
        self._saturated = False

    # -- helpers ---------------------------------------------------------
    def _rot(self):
        return self.data.xmat[self._base].reshape(3, 3)

    def _tilt_deg(self):
        return float(np.degrees(np.arccos(np.clip(self._rot()[2, 2], -1.0, 1.0))))

    def _scan_contacts(self):
        feet = np.zeros(4)
        non_foot = False
        for c in self.data.contact[:self.data.ncon]:
            if self._floor not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == self._floor else c.geom1
            if other in self._feet:
                feet[self._feet.index(other)] = 1.0
            else:
                non_foot = True
        self._contacts, self._non_foot = feet, non_foot

    def _instability_counts(self):
        """MuJoCo's bad-qpos/qvel/qacc warning counters (incremented on an internal reset)."""
        return tuple(int(self.data.warning[w].number) for w in _INSTABILITY_WARNINGS)

    def _state_finite(self):
        """Simulator state the env reads or steps: positions, velocities, accelerations,
        controls, actuator forces and the base rotation."""
        d = self.data
        return bool(all(np.isfinite(a).all() for a in
                        (d.qpos, d.qvel, d.qacc, d.ctrl, d.actuator_force, d.xmat)))

    def _obs(self):
        rot = self._rot()
        d = self.data
        obs = np.concatenate([
            rot[2, :],                               # world gravity-up axis in body frame
            d.qvel[3:6],                             # free-joint angular vel is in body frame
            rot.T @ d.qvel[0:3],                     # linear velocity, body frame
            [d.qpos[2]],
            d.qpos[self._qadr] - Q_NEUTRAL,
            d.qvel[self._dadr],
            self._prev_action,
            self._contacts,
        ])
        return obs.astype(np.float32)

    def _spawn(self, joint_pose):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self._qadr] = joint_pose
        mujoco.mj_forward(self.model, self.data)
        # Same computation as tools/mujoco_feasibility.py (spawn-height fix).
        floor_z = self.data.geom_xpos[self._floor, 2]
        lowest = min(self.data.geom_xpos[g, 2] - self.model.geom_size[g, 0]
                     for g in self._feet)
        self.data.qpos[2] += floor_z - lowest
        self.data.ctrl[:] = Q_NEUTRAL
        mujoco.mj_forward(self.model, self.data)

    # -- gym API ---------------------------------------------------------
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        noise = self.np_random.uniform(-RESET_NOISE, RESET_NOISE, 8)
        self._spawn(np.clip(Q_NEUTRAL + noise, self._lo, self._hi))
        self._prev_action = np.zeros(8)
        self._steps = 0
        self._saturated = False
        self._scan_contacts()
        return self._obs(), {"x": float(self.data.qpos[0]), "y": float(self.data.qpos[1])}

    def step(self, action):
        # Snapshot the incoming state first: qacc, actuator_force and xmat are recomputed by
        # mj_step without a warning, so non-finite values there would otherwise vanish.
        incoming_finite = self._state_finite()
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        target = np.clip(Q_NEUTRAL + ACTION_SCALE * action, self._lo, self._hi)
        self.data.ctrl[:] = target
        x0 = float(self.data.qpos[0])
        saturated = False
        state_finite = incoming_finite
        for _ in range(self.n_substeps):
            before = self._instability_counts()
            t0 = float(self.data.time)
            mujoco.mj_step(self.model, self.data)
            # MuJoCo resets non-finite qpos/qvel/qacc internally, which leaves a finite
            # state behind: a counted warning or a clock that did not advance is a failure.
            state_finite &= (self._instability_counts() == before
                             and self.data.time > t0 and self._state_finite())
            saturated |= bool((np.abs(self.data.actuator_force)
                               >= self._force_cap - 1e-9).any())
        self._steps += 1
        self._saturated = saturated
        self._scan_contacts()

        vx = (float(self.data.qpos[0]) - x0) / CONTROL_DT
        vy = float(self.data.qvel[1])
        wz = float((self._rot() @ self.data.qvel[3:6])[2])   # world yaw rate
        tilt = self._tilt_deg()
        fell = tilt > FALL_TILT_DEG or float(self.data.qpos[2]) < FALL_HEIGHT
        effort = float(np.mean((self.data.actuator_force / FORCE_CAP) ** 2))
        reward = (W_FORWARD * float(np.clip(vx, -VX_CLIP, VX_CLIP))
                  + W_ALIVE * float(not fell)
                  + W_SUPPORT * float(self._contacts.sum() >= 2)
                  - W_DRAG * float(self._non_foot)
                  - W_LATERAL * abs(vy)
                  - W_YAW * abs(wz)
                  - W_ACTION_RATE * float(np.sum((action - self._prev_action) ** 2))
                  - W_EFFORT * effort
                  - W_FALL * float(fell))
        self._prev_action = action
        obs = self._obs()
        finite = bool(state_finite and self._state_finite()
                      and np.isfinite(obs).all() and np.isfinite(reward))
        if not finite:  # keep training alive; evaluator reports this
            obs, reward, fell = np.nan_to_num(obs), -W_FALL, True
        truncated = (not fell) and self._steps >= self.episode_steps
        info = {"x": float(self.data.qpos[0]), "y": float(self.data.qpos[1]),
                "tilt_deg": tilt, "fell": bool(fell), "finite": finite,
                "saturated": saturated, "n_feet": int(self._contacts.sum())}
        return obs, float(reward), bool(fell), truncated, info

    def render(self):
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, 360, 480)
        self._renderer.update_scene(self.data, camera=self._camera())
        return self._renderer.render()

    def _camera(self):
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = self.data.qpos[:3]
        cam.distance, cam.azimuth, cam.elevation = 0.45, 135.0, -20.0
        return cam

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
