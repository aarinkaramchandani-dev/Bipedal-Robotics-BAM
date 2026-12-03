"""
Shared code for the biped experiments: load the robot, move it, measure it, film it.

    from biped.sim_core import run
    result = run("walk", "m6", record_frames=True)

Servo kinds:
  "default"  what a typical MuJoCo setup does: an ideal position servo with the
             STS3215's stiffness and torque limit, but no friction, no back-EMF,
             no gearbox inertia and no speed limit
  "m1"       BAM's simple STS3215 model
  "m6"       BAM's detailed STS3215 model
  "standin"  simulated stand-in for our real servos (see servo_models.py)
"""

import os
from dataclasses import dataclass, field

import mujoco
import numpy as np
from bam.mujoco import MujocoController

from servo_models import KP, VIN, load_servo_model

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_XML = os.path.join(HERE, "biped.xml")
JOINTS = ["l_hip", "l_knee", "l_ankle", "r_hip", "r_knee", "r_ankle"]
SERVO_KINDS = ["default", "m1", "m6", "standin"]
LABELS = {
    "default": "Default MuJoCo servo",
    "m1": "BAM simple (m1)",
    "m6": "BAM detailed (m6)",
    "standin": "Stand-in 'real' servo (sim)",
}

LEG = 0.1               # thigh and shin length [m]
CROUCH = np.radians(20)  # resting knee bend, so the legs aren't locked straight
SETTLE_S = 0.5           # time to settle on the ground before the motion starts
FALL_HEIGHT = 0.07       # the torso dropping this far below its start means it collapsed [m]
FPS = 15
# The deepest squat lowers the torso by this much on purpose [m]
LOWEST_PLANNED_DROP = 2 * LEG * (np.cos(CROUCH) - np.cos(CROUCH + np.radians(35)))


# ---------------------------------------------------------------- motions

def _ease(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def _leg(hip, knee):
    """Joint angles for one leg, with the ankle keeping the foot flat."""
    return [hip, knee, -(hip + knee)]


def squat(t):
    """Two slow squats: bend from 20 deg to 55 deg and back up."""
    depth = np.radians(35) * 0.5 * (1 - np.cos(2 * np.pi * t / 3.0)) * _ease(t / 0.5)
    a = CROUCH + depth
    return np.array(_leg(-a, 2 * a) + _leg(-a, 2 * a))


def _gait(t, stride_deg, seconds, steps_per_s=1.0):
    """Open-loop alternating gait. stride_deg = 0 steps in place."""
    s = _ease(t / 1.0) * _ease((seconds - t) / 1.0)
    phase = 2 * np.pi * steps_per_s * t
    out = []
    for offset in (0.0, np.pi):  # left, right half a cycle apart
        p = phase + offset
        hip = -CROUCH + s * np.radians(stride_deg) * np.sin(p)
        # Lift the foot while the leg swings forward (hip moving forward)
        lift = s * np.radians(40) * max(0.0, -np.cos(p))
        knee = 2 * CROUCH + lift
        out += _leg(hip - lift / 2, knee)
    return np.array(out)


def walk(t):
    return _gait(t, stride_deg=14, seconds=MOTION_SECONDS["walk"])


def fast_walk(t):
    """Same gait at twice the speed: harder on the servos."""
    return _gait(t, stride_deg=14, seconds=MOTION_SECONDS["fast_walk"], steps_per_s=2.0)


def step_in_place(t):
    return _gait(t, stride_deg=0, seconds=MOTION_SECONDS["step_in_place"])


MOTIONS = {"squat": squat, "walk": walk, "fast_walk": fast_walk, "step_in_place": step_in_place}
MOTION_SECONDS = {"squat": 6.0, "walk": 8.0, "fast_walk": 6.0, "step_in_place": 6.0}


# ---------------------------------------------------------------- servos

class DefaultServo:
    """An ideal position servo, like MuJoCo's <position> actuator.

    Stiffness and torque limit are worked out from the STS3215 numbers BAM uses
    (firmware gain, voltage, motor constant), so the only difference from BAM
    is what BAM adds: friction, back-EMF, gearbox inertia, speed limit and delay.
    """

    ARMATURE = 1e-4  # MuJoCo-style tiny rotor inertia [kg m^2]

    def __init__(self, m, d):
        ref = load_servo_model("m6")
        act, kt, r = ref.actuator, ref.kt.value, ref.R.value
        volts_per_rad = KP * act.error_gain * ref.error_gain_ratio.value * VIN
        self.stiffness = volts_per_rad * kt / r          # [Nm/rad], about 21
        self.max_torque = act.max_pwm * VIN * kt / r     # [Nm], about 3.3
        self.m, self.d = m, d
        self.act_ids = [m.actuator(j).id for j in JOINTS]
        joint_ids = [m.joint(j).id for j in JOINTS]
        self.qpos_ids = m.jnt_qposadr[joint_ids]
        m.dof_armature[m.jnt_dofadr[joint_ids]] = self.ARMATURE
        self.q_target = np.zeros(len(JOINTS))

    def set_q_target(self, name, q):
        self.q_target[JOINTS.index(name)] = q

    def update(self):
        err = self.q_target - self.d.qpos[self.qpos_ids]
        torque = np.clip(self.stiffness * err, -self.max_torque, self.max_torque)
        self.d.ctrl[self.act_ids] = torque


def make_servos(kind, m, d):
    if kind == "default":
        return DefaultServo(m, d)
    return MujocoController(load_servo_model(kind), JOINTS, m, d)


# ---------------------------------------------------------------- running

@dataclass
class Result:
    motion: str
    servo: str
    time: np.ndarray                 # [s], motion time (settling removed)
    goal: np.ndarray                 # (steps, 6) commanded angles [deg]
    actual: np.ndarray               # (steps, 6) actual angles [deg]
    torso_x: np.ndarray              # forward position [m]
    torso_z: np.ndarray              # height change from the start [m]
    fell: bool
    frames: list = field(default_factory=list)

    @property
    def tracking_error_deg(self):
        """Average |goal - actual| per joint [deg]."""
        return np.mean(np.abs(self.goal - self.actual), axis=0)

    @property
    def distance_m(self):
        return float(self.torso_x[-1] - self.torso_x[0])


def _set_start_pose(m, d, motion_fn):
    q0 = motion_fn(0.0)
    for name, q in zip(JOINTS, q0):
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = q
    # Lower the torso by how much the crouch shortens the legs (+1 mm clearance)
    d.qpos[m.jnt_qposadr[m.joint("rail_z").id]] = -2 * LEG * (1 - np.cos(CROUCH)) - 0.004
    mujoco.mj_forward(m, d)


def run(motion, servo, duration=None, record_frames=False, width=320, height=250):
    """Simulate one motion with one servo kind and measure what happened."""
    motion_fn = MOTIONS[motion]
    duration = MOTION_SECONDS[motion] if duration is None else duration
    m = mujoco.MjModel.from_xml_path(ROBOT_XML)
    d = mujoco.MjData(m)
    _set_start_pose(m, d, motion_fn)
    servos = make_servos(servo, m, d)
    xi = m.jnt_qposadr[m.joint("rail_x").id]
    zi = m.jnt_qposadr[m.joint("rail_z").id]
    qi = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS]

    renderer = mujoco.Renderer(m, height, width) if record_frames else None
    frames, rows = [], []
    next_frame = 0.0
    total = SETTLE_S + duration
    z_start = None
    while d.time < total:
        t = max(0.0, d.time - SETTLE_S)
        goal = motion_fn(t)
        for name, q in zip(JOINTS, goal):
            servos.set_q_target(name, q)
        servos.update()
        mujoco.mj_step(m, d)
        if d.time < SETTLE_S:
            continue
        if z_start is None:
            z_start = d.qpos[zi]
        rows.append((t, goal, d.qpos[qi].copy(), d.qpos[xi], d.qpos[zi] - z_start))
        if renderer is not None and t >= next_frame:
            renderer.update_scene(d, camera="side")
            frames.append(renderer.render())
            next_frame += 1.0 / FPS
        if not np.all(np.isfinite(d.qpos)):
            raise RuntimeError(f"simulation blew up ({motion}, {servo}) at t={t:.2f}s")
    if renderer is not None:
        renderer.close()

    torso_z = np.array([r[4] for r in rows])
    return Result(
        motion=motion,
        servo=servo,
        time=np.array([r[0] for r in rows]),
        goal=np.degrees(np.array([r[1] for r in rows])),
        actual=np.degrees(np.array([r[2] for r in rows])),
        torso_x=np.array([r[3] for r in rows]),
        torso_z=torso_z,
        fell=bool(np.min(torso_z) < -(LOWEST_PLANNED_DROP + FALL_HEIGHT)),
        frames=frames,
    )


# ---------------------------------------------------------------- pictures

def save_side_by_side_gif(results, path, title=None, start_s=0.0, seconds=None):
    """Put several runs' videos next to each other, labeled, as one GIF.

    start_s / seconds pick a clip, to keep the file small enough for a README.
    """
    from PIL import Image, ImageDraw, ImageFont

    n = min(len(r.frames) for r in results)
    first = int(start_s * FPS)
    last = n if seconds is None else min(n, first + int(seconds * FPS))
    w, h = results[0].frames[0].shape[1], results[0].frames[0].shape[0]
    top = 34 if title else 0
    try:
        font = ImageFont.truetype("Helvetica.ttc", 18)
        small = ImageFont.truetype("Helvetica.ttc", 15)
    except OSError:
        font = small = ImageFont.load_default()

    images = []
    for i in range(first, last):
        canvas = Image.new("RGB", (w * len(results), h + top), (255, 255, 255))
        draw = ImageDraw.Draw(canvas)
        if title:
            draw.text((10, 8), title, fill=(30, 30, 30), font=font)
        for k, r in enumerate(results):
            canvas.paste(Image.fromarray(r.frames[i]), (k * w, top))
            label = LABELS[r.servo]
            draw.rectangle([k * w + 6, top + 6, k * w + 14 + 8 * len(label), top + 28], fill=(255, 255, 255))
            draw.text((k * w + 10, top + 8), label, fill=(30, 30, 30), font=small)
        images.append(canvas.quantize(colors=64, method=Image.Quantize.MEDIANCUT))
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    images[0].save(path, save_all=True, append_images=images[1:],
                   duration=int(1000 / FPS), loop=0, optimize=True)
