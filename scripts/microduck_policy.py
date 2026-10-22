"""The Microduck policy contract, as the robot's own runtime implements it.

Ported from pollen-robotics/microduck (duck-control/src/obs.rs, duck-control/src/model.rs,
robotd/src/control.rs) so a policy sees in simulation exactly what it sees on the robot:

    obs[61] = gyro(3)                rad/s, trunk frame
              gravity(3)             projected gravity, trunk frame, unit vector (upright = 0,0,-1)
              joint_pos - home(14)   mouth excluded
              joint_vel(14)          mouth excluded, one control step old (Dynamixel firmware)
              last_action(14)        raw previous output
              command(13)            vx, vy, vyaw, neck_pitch, head_pitch, head_yaw, head_roll,
                                     0, 0, body z, body roll, body pitch, 0
    targets  = home + action_scale * action, then a first-order low-pass
               (head 0.5, legs 0.7, as trained)

No ROS here: the ROS runner and the MuJoCo reference share this module.
"""
from __future__ import annotations

import json
import math
import os
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Policy joints: the robot's 15 bus joints without the mouth (beak), in bus order
JOINTS = (
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
)
# duck-control DEFAULT_POSITION (= HOME_FRAME in training), mouth removed
HOME = np.array([0.0, -0.0873, -0.4579, -0.0049, 0.4530,
                 0.3491, 0.3491, 0.0, 0.0,
                 0.0, 0.0873, 0.4579, 0.0049, -0.4530])
HEAD = slice(5, 9)
LEGS = np.r_[0:5, 9:14]
OBS_LEN = 61
ACTION_LEN = 14

# robotd Tuning defaults
WALK_ACTION_SCALE = 0.9
HEAD_LOWPASS = 0.5
LEGS_LOWPASS = 0.7
# robotd [safety] limp_fall defaults: the runtime's only answer to a fall (robotd-params lib.rs)
LIMP_FALL = dict(
    tilt_z=-0.90,         # projected-gravity z already past this (~26 deg) before a prediction counts
    predict_z=-0.5,       # ... and extrapolated past this
    lookahead_s=0.3,
    debounce_s=0.06,
    still_rate=1.0,       # rad/s: landed once the gyro stays below this
    still_s=0.2,
    max_s=1.5,            # limp at most this long
    pose_s=0.6,           # ramp back to HOME
    gain_limp=50 / 200,   # gains relative to the running gain 200 (= kp 0.55)
    gain_pose=160 / 200,
    fallen_z=-0.5,        # safety's `fallen` verdict: gravity z past this (~60 deg) ...
    fallen_s=0.2,         # ... for this long; one sample back under it clears it
)
# Trained velocity command ranges (microduck_velocity_env_cfg.py)
TWIST_LIMITS = np.array([0.4, 0.3, 1.0])

HF_REPO = "pollen-robotics/microduck-policies"
# Pinned for reproducible comparisons; pass revision="main" for the latest set
HF_REVISION = "665ae4eb20bfe13bca1ef4ea6d4bb6b4a096e448"


def policy_dir(revision: str = HF_REVISION) -> Path:
    base = Path(os.environ.get("MICRODUCK_POLICY_DIR", Path.home() / ".cache" / "microduck_policies"))
    return base / revision


def fetch(filename: str, revision: str = HF_REVISION) -> Path:
    """Downloads one file of the official policy set (once) and returns its local path."""
    path = policy_dir(revision) / filename
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        url = f"https://huggingface.co/{HF_REPO}/resolve/{revision}/{filename}"
        tmp = path.with_suffix(path.suffix + ".part")
        urllib.request.urlretrieve(url, tmp)
        tmp.replace(path)
    return path


@dataclass
class PolicySpec:
    """One entry of the policy set's manifest.json, with the runtime's defaults filled in."""
    name: str
    file: str
    kind: str = "perpetual"
    mode: str = "walk"
    action_scale: float = WALK_ACTION_SCALE
    duration_s: float | None = None
    encoding: str = "constant"
    period_s: float = 0.0
    end_phase: float = 1.0
    description: str = ""


def load_manifest(revision: str = HF_REVISION) -> dict[str, PolicySpec]:
    manifest = json.loads(fetch("manifest.json", revision).read_text())
    if manifest.get("obs_len", OBS_LEN) != OBS_LEN or manifest.get("action_len", ACTION_LEN) != ACTION_LEN:
        raise ValueError("policy set does not match the 61 -> 14 contract")
    specs = {}
    for entry in manifest["policies"]:
        command = entry.get("command", {})
        name = entry.get("name", Path(entry["file"]).stem)
        scale = entry.get("action_scale")
        if scale is None:
            # robotd: the standing network and the ground pick run whole, the rest at the walking scale
            scale = 1.0 if name in ("alpha_stand", "ground_pick") else WALK_ACTION_SCALE
        specs[name] = PolicySpec(
            name=name, file=entry["file"], kind=entry.get("kind", "perpetual"),
            mode=entry.get("mode", "walk"), action_scale=scale,
            duration_s=entry.get("duration_s"), encoding=command.get("encoding", "constant"),
            period_s=command.get("period_s", 0.0), end_phase=command.get("end_phase", 1.0),
            description=entry.get("description", ""))
    return specs


def projected_gravity(quat_xyzw) -> np.ndarray:
    """World down (0, 0, -1) expressed in the body frame, from the body's orientation."""
    x, y, z, w = quat_xyzw
    # Third row of R (world <- body), negated: R^T @ (0, 0, -1)
    g = -np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])
    return g / max(np.linalg.norm(g), 1e-9)


@dataclass
class Command:
    twist: np.ndarray = field(default_factory=lambda: np.zeros(3))  # vx, vy, vyaw
    head: np.ndarray = field(default_factory=lambda: np.zeros(4))   # neck/head pitch, head yaw, roll
    body: np.ndarray = field(default_factory=lambda: np.zeros(3))   # z, roll, pitch


class Controller:
    """A gait policy plus optional one-shot skills, stepped once per 50 Hz control tick."""

    def __init__(self, gait: str = "velstand", revision: str = HF_REVISION,
                 joint_vel_lag: bool = True, lowpass: bool = True, limp_fall: bool = True):
        import onnxruntime as ort  # imported here so the module loads without it

        self._ort = ort
        self.revision = revision
        self.specs = load_manifest(revision)
        self.joint_vel_lag = joint_vel_lag
        self.lowpass = lowpass
        self.limp_fall = limp_fall
        self._sessions = {}
        self.gait = self._spec(gait, perpetual=True)
        self.reset()

    def _spec(self, name: str, perpetual: bool) -> PolicySpec:
        if name not in self.specs:
            raise KeyError(f"unknown policy '{name}', available: {', '.join(sorted(self.specs))}")
        spec = self.specs[name]
        if spec.mode != "walk":
            raise ValueError(f"'{name}' is a {spec.mode} policy; the simulated robot has no rollers")
        if perpetual and spec.kind != "perpetual":
            raise ValueError(f"'{name}' is {spec.kind}, not a gait")
        if not perpetual and spec.kind != "episodic":
            raise ValueError(f"'{name}' is {spec.kind}, not a one-shot skill")
        return spec

    def _session(self, spec: PolicySpec):
        if spec.file not in self._sessions:
            path = fetch(spec.file, self.revision)
            opts = self._ort.SessionOptions()
            opts.intra_op_num_threads = 1
            session = self._ort.InferenceSession(str(path), opts, providers=["CPUExecutionProvider"])
            inputs = [i.name for i in session.get_inputs()]
            if inputs != ["obs"]:
                raise ValueError(f"{spec.file}: recurrent or unknown input contract {inputs}")
            self._sessions[spec.file] = session
        return self._sessions[spec.file]

    def reset(self):
        self._reset_episode()
        self.skill: PolicySpec | None = None
        self.skill_time = 0.0
        # Fall recovery: "policy", "limp" or "posing"; gain_ratio scales the servos' kp
        self.mode = "policy"
        self.gain_ratio = 1.0
        self._falling_for = 0.0
        self._fallen = False
        self._down_for = 0.0
        self._mode_time = 0.0
        self._still_for = 0.0
        self._pose_from = None
        self._session(self.gait)

    def _reset_episode(self):
        """What robotd's controller.reset() clears: the action history and the low-pass anchor."""
        self.last_action = np.zeros(ACTION_LEN, np.float32)
        self.prev_targets = None
        self.prev_joint_vel = None

    def start_skill(self, name: str):
        self.skill = self._spec(name, perpetual=False)
        self._session(self.skill)
        self.skill_time = 0.0

    @property
    def active(self) -> str:
        if self.mode != "policy":
            return self.mode
        return self.skill.name if self.skill else self.gait.name

    def step(self, gyro, gravity, joint_pos, joint_vel, command: Command, dt: float = 0.02) -> np.ndarray:
        """One control tick. joint_pos / joint_vel in JOINTS order. Returns 14 joint targets;
        apply them at kp × self.gain_ratio (the fall recovery changes the gains)."""
        gyro = np.asarray(gyro, float)
        gravity = np.asarray(gravity, float)
        joint_pos = np.asarray(joint_pos, float)
        if self.limp_fall and self.skill is None:  # robotd: a running skill switches the reflex off
            targets = self._fall_recovery(gyro, gravity, joint_pos, dt)
            if targets is not None:
                return targets
        return self._policy_step(gyro, gravity, joint_pos, joint_vel, command, dt)

    def _fall_recovery(self, gyro, gravity, joint_pos, dt):
        """robotd's limp-fall sequence. Returns targets while it owns the robot, else None.

        policy: watch for a fall *starting* (duck-control FallPredictor): already tilted, still
                tipping (dgz/dt = -(wx gy - wy gx) > 0), and predicted past predict_z after the
                lookahead, held for the debounce.
        limp:   gains at gain_limp, joints commanded where they are, until the gyro has stayed
                below still_rate for still_s (or max_s).
        posing: ramp from the landed pose to HOME over pose_s at gain_pose, then hand back to
                the policy with a fresh episode; velstand stands the robot up from there.
        """
        cfg = LIMP_FALL
        self._mode_time += dt
        # duck-control Safety: the `fallen` verdict, latched after fallen_s past fallen_z and
        # cleared by a single sample back under it
        if gravity[2] > cfg["fallen_z"]:
            self._down_for += dt
            self._fallen = self._fallen or self._down_for >= cfg["fallen_s"]
        else:
            self._down_for, self._fallen = 0.0, False
        if self.mode == "policy":
            # robotd: only a robot that is not already down is watched. A stand-up rocks, and a
            # rock is a tilt with a rate on it; without this gate the get-up would trigger the
            # limp again and loop limp -> pose -> stand forever.
            if self._fallen:
                self._falling_for = 0.0
                return None
            gz = gravity[2]
            gz_rate = -(gyro[0] * gravity[1] - gyro[1] * gravity[0])
            predicted = gz + gz_rate * cfg["lookahead_s"]
            falling = gz > cfg["tilt_z"] and gz_rate > 0 and predicted > cfg["predict_z"]
            self._falling_for = self._falling_for + dt if falling else 0.0
            if self._falling_for < cfg["debounce_s"]:
                return None
            self.mode, self._mode_time, self._still_for = "limp", 0.0, 0.0
            self.gain_ratio = cfg["gain_limp"]
        if self.mode == "limp":
            still = np.linalg.norm(gyro) < cfg["still_rate"]
            self._still_for = self._still_for + dt if still else 0.0
            if self._still_for < cfg["still_s"] and self._mode_time < cfg["max_s"]:
                return joint_pos.copy()
            self.mode, self._mode_time, self._pose_from = "posing", 0.0, joint_pos.copy()
            self.gain_ratio = cfg["gain_pose"]
        if self.mode == "posing":
            t = min(1.0, self._mode_time / cfg["pose_s"])
            if t < 1.0:
                return self._pose_from + t * (HOME - self._pose_from)
            self.mode, self.gain_ratio, self._falling_for = "policy", 1.0, 0.0
            self._reset_episode()
        return None

    def _policy_step(self, gyro, gravity, joint_pos, joint_vel, command: Command, dt: float) -> np.ndarray:
        joint_pos = np.asarray(joint_pos, float)
        joint_vel = np.asarray(joint_vel, float)
        observed_vel = joint_vel
        if self.joint_vel_lag:
            observed_vel = self.prev_joint_vel if self.prev_joint_vel is not None else joint_vel
            self.prev_joint_vel = joint_vel

        spec = self.gait
        twist = np.clip(command.twist, -TWIST_LIMITS, TWIST_LIMITS)
        head, body = command.head, command.body
        if self.skill is not None:
            spec = self.skill
            self.skill_time += dt
            if spec.encoding == "phase":
                phase = self.skill_time / spec.period_s
                twist = np.array([math.cos(2 * math.pi * phase), math.sin(2 * math.pi * phase), 0.0])
            else:
                twist = np.zeros(3)  # one-shots run on an all-zero command
            head, body = np.zeros(4), np.zeros(3)

        obs = np.concatenate([
            np.asarray(gyro, float), np.asarray(gravity, float), joint_pos - HOME, observed_vel,
            self.last_action, twist, head, [0.0, 0.0], body, [0.0],
        ]).astype(np.float32)[None, :]
        action = self._session(spec).run(None, {"obs": obs})[0][0]
        self.last_action = action.astype(np.float32)

        targets = HOME + spec.action_scale * action
        if self.lowpass and self.prev_targets is not None:
            targets[HEAD] = HEAD_LOWPASS * targets[HEAD] + (1 - HEAD_LOWPASS) * self.prev_targets[HEAD]
            targets[LEGS] = LEGS_LOWPASS * targets[LEGS] + (1 - LEGS_LOWPASS) * self.prev_targets[LEGS]
        self.prev_targets = targets

        if self.skill is not None and self.skill.duration_s is not None and self.skill_time >= self.skill.duration_s:
            self.skill = None  # hand back to the gait, keeping the previous action
        return targets


# --- evaluation: one command schedule and one scoring, shared by the simulator and MuJoCo ---

# (label, seconds, vx, vy, vyaw)
EVAL_SCHEDULE = (
    ("stand", 5.0, 0.0, 0.0, 0.0),
    ("forward 0.2", 6.0, 0.2, 0.0, 0.0),
    ("forward 0.35", 5.0, 0.35, 0.0, 0.0),
    ("backward 0.15", 5.0, -0.15, 0.0, 0.0),
    ("left 0.15", 5.0, 0.0, 0.15, 0.0),
    ("turn 0.8", 5.0, 0.0, 0.0, 0.8),
    ("stand again", 5.0, 0.0, 0.0, 0.0),
)
FALL_TILT_DEG = 45.0


def schedule_command(t: float):
    """(label, twist) at time t of EVAL_SCHEDULE, or (None, zeros) once it is over."""
    for label, seconds, *twist in EVAL_SCHEDULE:
        if t < seconds:
            return label, np.array(twist)
        t -= seconds
    return None, np.zeros(3)


def summarize(samples):
    """samples: (t, label, x, y, yaw, trunk height, tilt deg), world frame, z up.
    Velocities come from pose differences (identical for every simulator), expressed in the
    heading frame, and each phase is scored over its settled last 60 %. Returns printable rows."""
    t = np.array([s[0] for s in samples])
    xy = np.array([[s[2], s[3]] for s in samples])
    yaw = np.unwrap(np.array([s[4] for s in samples]))
    dt = np.gradient(t)
    dxy = np.gradient(xy, axis=0) / dt[:, None]
    c, sn = np.cos(yaw), np.sin(yaw)
    vel = np.stack([c * dxy[:, 0] + sn * dxy[:, 1], -sn * dxy[:, 0] + c * dxy[:, 1], np.gradient(yaw) / dt], axis=1)
    rows = []
    for label, seconds, *cmd in EVAL_SCHEDULE:
        idx = [i for i, s in enumerate(samples) if s[1] == label]
        if not idx:
            rows.append(f"{label:14s} not reached")
            continue
        settled = [i for i in idx if t[i] - t[idx[0]] >= 0.4 * seconds] or idx
        meas = vel[settled].mean(axis=0)
        height = float(np.mean([samples[i][5] for i in settled]))
        tilt = max(samples[i][6] for i in idx)
        rows.append(f"{label:14s} cmd vx {cmd[0]:+.2f} vy {cmd[1]:+.2f} wz {cmd[2]:+.2f} | "
                    f"got vx {meas[0]:+.3f} vy {meas[1]:+.3f} wz {meas[2]:+.3f} | "
                    f"height {height:.3f} m, max tilt {tilt:4.1f} deg{'  FELL' if tilt > FALL_TILT_DEG else ''}")
    return rows


# --- get-up evaluation: push the standing robot over and time the recovery ---

GETUP_DIRECTIONS = ("front", "back", "left", "right")  # the order of the simulator's ~/push
GETUP_SETTLE_S = 4.0    # standing before each push
GETUP_WATCH_S = 10.0    # watched after each push
UPRIGHT_TILT_DEG = 20.0
UPRIGHT_HEIGHT = 0.10
UPRIGHT_HOLD_S = 1.0


def summarize_getup(trials):
    """trials: [(direction, [(t since push, tilt deg, trunk height, mode), ...])]. Returns rows."""
    rows = []
    for direction, samples in trials:
        tilt = max(s[1] for s in samples)
        fell = tilt > FALL_TILT_DEG
        limped = any(s[3] == "limp" for s in samples)
        up_at, held_since = None, None
        for t, tl, h, _ in samples:
            upright = tl < UPRIGHT_TILT_DEG and h > UPRIGHT_HEIGHT
            held_since = (held_since if held_since is not None else t) if upright else None
            if fell and upright and held_since is not None and t - held_since >= UPRIGHT_HOLD_S and up_at is None:
                up_at = held_since
        if not fell:
            result = "stayed up (pushed, did not fall)"
        elif up_at is not None:
            result = f"FELL, back up {up_at:.1f} s after the push"
        else:
            result = f"FELL, still down after {GETUP_WATCH_S:.0f} s"
        rows.append(f"push {direction:5s} | max tilt {tilt:5.1f} deg | limp {'yes' if limped else 'no '} | {result}")
    return rows
