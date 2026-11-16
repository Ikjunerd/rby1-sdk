# MuJoCo Teleoperation (local physics loop, grippers included)
# The rby1-sim container drives only the 24 joints the robot SDK knows about: the finger
# slide joints are in its model, but no actuator is attached to them and its
# GripperCommandService only logs the request. So nothing reaching it through the SDK can
# move a finger.
#
# This script runs MuJoCo itself instead, on the same rby1a v1.2 model plus the scene
# objects in rby1-sim/scene/custom, and adds an actuator to each gripper. There is no
# gRPC server in between: the pad drives the model directly, using the same controls as
# 90_gamepad_teleop.py.
#
#   arms   : position servos + gravity compensation, targets from a damped least-squares
#            IK on the commanded pose (ee frame = SDK's ee_right / ee_left)
#   grips  : position servo on one finger of each hand; the model's equality constraint
#            mirrors the other finger. Grip force is capped by GRIP_FORCE.
#   base   : welded to the world (the teleop does not drive the wheels)
#
# Requires `pip install mujoco==3.2.0` -- the version the sim container ships. MuJoCo 4.x
# refuses the model (it includes WHEEL/geoms.xml twice).
#
# Usage example:
#     python 95_mujoco_teleop.py                 # viewer + gamepad
#     python 95_mujoco_teleop.py --no-objects    # robot only, no table / user object
#     python 95_mujoco_teleop.py --demo          # scripted run, no pad needed
#     python 95_mujoco_teleop.py --demo --headless
#
# Controls (same as 90_gamepad_teleop.py):
#   Left stick / D-pad : one 2 cm step in x / y / z per push
#   Right stick X      : one wrist-yaw step per push
#   L / R / L+R        : control RIGHT / LEFT / BOTH arms
#   LT / RT            : toggle the RIGHT / LEFT gripper open<->closed
#   R stick click      : print joint angles, end effector poses and finger gaps
#   Back               : return both arms to the ready pose
#   Ctrl+C / close viewer : stop

import argparse
import importlib
import logging
import os
import signal
import sys
import tempfile
import time

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

helper = importlib.import_module("00_helper")
joystick = importlib.import_module("00_helper_joystick")

logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s")

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
ROBOT_XML = os.path.join(REPO, "models", "rby1a", "mujoco", "rby1_v1.2.xml")
CUSTOM_DIR = os.path.join(REPO, "rby1-sim", "scene", "custom")

SIDES = ("right", "left")
TORSO = [f"torso_{i}" for i in range(6)]
ARM = {side: [f"{side}_arm_{i}" for i in range(7)] for side in SIDES}
HEAD = ["head_0", "head_1"]
EE_BODY = {"right": "EE_BODY_R", "left": "EE_BODY_L"}
# Driven finger per hand. Both sit on 0..0.05: 0 is closed (6 mm gap), 0.05 open (106 mm).
FINGER = {"right": "gripper_finger_r2", "left": "gripper_finger_l2"}
FINGER_PAIR = {"right": ("ee_finger_r1", "ee_finger_r2"), "left": ("ee_finger_l1", "ee_finger_l2")}

READY_TORSO = np.deg2rad([0.0, 45.0, -90.0, 45.0, 0.0, 0.0])
READY_ARM = {"right": helper.READY_RIGHT_ARM, "left": helper.READY_LEFT_ARM}

GRIP_OPEN, GRIP_CLOSED = 0.05, 0.0
GRIP_FORCE = 60.0       # N, per hand

CONTROL_DT = 0.01       # 100 Hz control / render
STEP_SIZE = 0.02        # m per push
YAW_STEP = 0.10         # rad per push
LIN_VEL = 0.15          # m/s, commanded pose speed
ANG_VEL = 1.0           # rad/s
IK_ITERS = 3
IK_DAMPING = 0.05
IK_MAX_DQ = 0.05        # rad per iteration
NULL_GAIN = 0.05        # pull toward the ready pose in the arm's null space


# rby1_v1.2.xml places the left fingers wrong: l2 lacks the 180 deg turn about z that r2
# has, so both left fingers slide the same way and the gap never changes. The URDF has l1
# at +x unrotated and l2 at -x turned by pi, i.e. the same layout as the right hand.
_LEFT_FINGER_FIX = [
    ('<body name="ee_finger_l1" pos="-0.003 0 -0.2001" >',
     '<body name="ee_finger_l1" pos="0.003 0 -0.2001">'),
    ('<body name="ee_finger_l2" pos="0.003 0 -0.2001" >',
     '<body name="ee_finger_l2" pos="-0.003 0 -0.2001" quat="0 0 0 1">'),
]

# A flat pad on the gripping face of all four fingers. The stock finger mesh collides as a
# convex hull, which gives ONE contact point per finger: a thin part then creeps out of the
# grip over a couple of seconds, and once the hull is deeper into the part than the part is
# thick, MuJoCo flips the contact normal from sideways to vertical and the fingers close
# straight through it. A box pad meets a box-shaped part face to face -- four contact points
# that hold. The pad sits flush with the mesh's inner face (3.3 mm from the finger origin)
# and covers the lower 50 mm of it; priority makes its friction govern the contact.
_FINGER_PAD = [(
    '<include file="./assets/EE_FINGER/geoms.xml" />',
    '<include file="./assets/EE_FINGER/geoms.xml" />'
    '<geom type="box" size="0.0015 0.016 0.025" pos="-0.0023 0 -0.030"'
    ' rgba="0.1 0.7 0.2 0.5" group="3" contype="1" conaffinity="0"'
    ' condim="4" friction="2 0.05 0.01" priority="2" solref="0.004 1"/>',
)]


def _patched_robot(tmp):
    """Copy of rby1_v1.2.xml next to the scene, with the left fingers fixed.

    Its ./assets/... includes stay relative and resolve through an assets symlink. (Making
    them absolute does not work: the file includes WHEEL/geoms.xml twice, and MuJoCo only
    tolerates that while the two spellings stay relative.)
    """
    os.symlink(os.path.join(os.path.dirname(ROBOT_XML), "assets"), os.path.join(tmp, "assets"))
    with open(ROBOT_XML) as f:
        xml = f.read()
    for old, new in _LEFT_FINGER_FIX + _FINGER_PAD:
        if old not in xml:
            raise RuntimeError(f"rby1_v1.2.xml changed, finger patch no longer applies: {old}")
        xml = xml.replace(old, new)
    path = os.path.join(tmp, "rby1_v1.2_patched.xml")
    with open(path, "w") as f:
        f.write(xml)
    return path


def build_scene(objects=True):
    """Write the scene wrapper to a temp dir and return its path.

    The temp dir mirrors the sim container's models/rby1a/mujoco: scene, robot file,
    assets/ and custom/ side by side, so every relative path inside resolves as it does
    there. (MuJoCo 3.2 mis-resolves nested relative includes across directories.)
    """
    tmp = tempfile.mkdtemp(prefix="rby1_mujoco_")
    robot_xml = _patched_robot(tmp)
    include_objects = ""
    if objects and os.path.isfile(os.path.join(CUSTOM_DIR, "objects.xml")):
        os.symlink(CUSTOM_DIR, os.path.join(tmp, "custom"))
        include_objects = '<include file="./custom/objects.xml"/>'

    pos = lambda j: f'<position name="{j}_act" joint="{j}" kp="4000" kv="400" inheritrange="1"/>'
    servos = "\n".join(pos(j) for j in TORSO + ARM["right"] + ARM["left"] + HEAD)
    grips = "\n".join(
        f'<position name="{side}_grip_act" joint="{FINGER[side]}" kp="1000" kv="100" '
        f'ctrlrange="{GRIP_CLOSED} {GRIP_OPEN}" forcelimited="true" forcerange="-{GRIP_FORCE} {GRIP_FORCE}"/>'
        for side in SIDES
    )
    xml = f"""<mujoco model="rby1a_local">
  <!-- impratio: 마찰 구속의 임피던스를 법선 대비 몇 배로 둘지. 기본값 1 이면 쥔 물체가
       초당 2~3 mm 씩 스르륵 빠져나온다 (미끄러지는 게 아니라 구속이 물러서 생기는 크리프).
       10 이면 멈춘다. 20 까지 올리면 손가락이 물체를 뚫고 닫히면서 불안정해진다. -->
  <option timestep="0.002" solver="CG" iterations="30" tolerance="1e-6" impratio="10"/>
  <default>
    <default class="visual"><geom group="2" type="mesh" contype="0" conaffinity="0"/></default>
    <default class="collision"><geom group="3" type="mesh" contype="1" conaffinity="0"/></default>
    <default class="in-model-collision"><geom group="2" contype="0" conaffinity="0" rgba="0.3 0 0 0.0"/></default>
  </default>
  <include file="{robot_xml}"/>
  {include_objects}
  <equality><weld name="base_fix" body1="base"/></equality>
  <actuator>
    <velocity name="left_wheel_act" joint="left_wheel" kv="100"/>
    <velocity name="right_wheel_act" joint="right_wheel" kv="100"/>
{servos}
{grips}
  </actuator>
</mujoco>
"""
    path = os.path.join(tmp, "scene.xml")
    with open(path, "w") as f:
        f.write(xml)
    return path


class Sim:
    def __init__(self, objects=True):
        self.m = mujoco.MjModel.from_xml_path(build_scene(objects))
        self.d = mujoco.MjData(self.m)
        self.kin = mujoco.MjData(self.m)   # scratch data for IK, never stepped
        m = self.m

        jid = lambda n: m.joint(n).id
        self.qadr = lambda names: np.array([m.jnt_qposadr[jid(n)] for n in names])
        self.vadr = lambda names: np.array([m.jnt_dofadr[jid(n)] for n in names])
        self.aid = lambda n: m.actuator(n).id

        self.arm_q = {s: self.qadr(ARM[s]) for s in SIDES}
        self.arm_v = {s: self.vadr(ARM[s]) for s in SIDES}
        self.arm_act = {s: np.array([self.aid(f"{j}_act") for j in ARM[s]]) for s in SIDES}
        self.arm_lo = {s: m.jnt_range[[jid(j) for j in ARM[s]], 0] for s in SIDES}
        self.arm_hi = {s: m.jnt_range[[jid(j) for j in ARM[s]], 1] for s in SIDES}
        self.ee = {s: m.body(EE_BODY[s]).id for s in SIDES}
        self.grip_act = {s: self.aid(f"{s}_grip_act") for s in SIDES}
        # Gravity compensation on every servoed joint; fingers and base are left alone.
        self.comp_v = self.vadr(TORSO + ARM["right"] + ARM["left"] + HEAD)

        # Start already in the ready pose, grippers open.
        d = self.d
        d.qpos[self.qadr(TORSO)] = READY_TORSO
        d.ctrl[[self.aid(f"{j}_act") for j in TORSO]] = READY_TORSO
        for s in SIDES:
            d.qpos[self.arm_q[s]] = READY_ARM[s]
            d.ctrl[self.arm_act[s]] = READY_ARM[s]
        mujoco.mj_forward(m, d)

        self.q_cmd = {s: READY_ARM[s].copy() for s in SIDES}
        self.closed = {s: False for s in SIDES}
        for s in SIDES:
            self.set_grip(s, False)

        p0, R0 = self.ee_pose(self.d)
        self.origin = {s: (p0[s].copy(), R0[s].copy()) for s in SIDES}
        self.goal = {s: {"p": p0[s].copy(), "yaw": 0.0} for s in SIDES}
        self.cmd = {s: {"p": p0[s].copy(), "yaw": 0.0} for s in SIDES}

    # ── state ────────────────────────────────────────────────────────────────────────
    def ee_pose(self, data):
        return (
            {s: data.xpos[self.ee[s]].copy() for s in SIDES},
            {s: data.xmat[self.ee[s]].reshape(3, 3).copy() for s in SIDES},
        )

    def finger_gap(self, side):
        a, b = FINGER_PAIR[side]
        return float(np.linalg.norm(self.d.body(a).xpos - self.d.body(b).xpos))

    # ── commands ─────────────────────────────────────────────────────────────────────
    def set_grip(self, side, closed):
        self.closed[side] = closed
        self.d.ctrl[self.grip_act[side]] = GRIP_CLOSED if closed else GRIP_OPEN

    def toggle_grip(self, side):
        self.set_grip(side, not self.closed[side])
        logging.info("%s gripper %s", side.upper(), "closed" if self.closed[side] else "open")

    def jog(self, sides, delta=None, yaw=None):
        for s in sides:
            g = self.goal[s]
            if delta is not None:
                p0 = self.origin[s][0]
                g["p"] = np.clip(g["p"] + delta, p0 - helper.BOX, p0 + helper.BOX)
            if yaw is not None:
                g["yaw"] += yaw

    def go_ready(self):
        for s in SIDES:
            self.goal[s] = {"p": self.origin[s][0].copy(), "yaw": 0.0}
        logging.info("Returning to the ready pose.")

    # ── control ──────────────────────────────────────────────────────────────────────
    def _advance_cmd(self, dt):
        """Move each commanded pose toward its goal at LIN_VEL / ANG_VEL."""
        for s in SIDES:
            c, g = self.cmd[s], self.goal[s]
            dp = g["p"] - c["p"]
            n = np.linalg.norm(dp)
            c["p"] = g["p"].copy() if n <= LIN_VEL * dt else c["p"] + dp / n * LIN_VEL * dt
            c["yaw"] += np.clip(g["yaw"] - c["yaw"], -ANG_VEL * dt, ANG_VEL * dt)

    def _ik(self, side):
        """Damped least squares on the commanded joints, with a null-space pull to ready."""
        m, k = self.m, self.kin
        target_p = self.cmd[side]["p"]
        target_R = self.origin[side][1] @ helper.rot_z(self.cmd[side]["yaw"])
        tq = np.empty(4)
        mujoco.mju_mat2Quat(tq, target_R.flatten())
        cols = self.arm_v[side]
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(IK_ITERS):
            k.qpos[self.arm_q[side]] = self.q_cmd[side]
            mujoco.mj_kinematics(m, k)
            mujoco.mj_comPos(m, k)
            p = k.xpos[self.ee[side]]
            R = k.xmat[self.ee[side]].reshape(3, 3)
            q = np.empty(4)
            mujoco.mju_mat2Quat(q, R.flatten())
            rot_err = np.empty(3)
            mujoco.mju_subQuat(rot_err, tq, q)          # in the current ee frame
            err = np.concatenate([target_p - p, R @ rot_err])
            mujoco.mj_jacBody(m, k, jacp, jacr, self.ee[side])
            J = np.vstack([jacp[:, cols], jacr[:, cols]])
            JJt = J @ J.T + IK_DAMPING**2 * np.eye(6)
            J_pinv = J.T @ np.linalg.inv(JJt)
            # Exact projector: the damped J_pinv is not one, and leaks the ready-pose pull
            # into the task as a steady ~1 cm offset.
            null = (np.eye(7) - np.linalg.pinv(J) @ J) @ (NULL_GAIN * (READY_ARM[side] - self.q_cmd[side]))
            dq = np.clip(J_pinv @ err + null, -IK_MAX_DQ, IK_MAX_DQ)
            self.q_cmd[side] = np.clip(self.q_cmd[side] + dq, self.arm_lo[side], self.arm_hi[side])

    def control(self, dt):
        self._advance_cmd(dt)
        self.kin.qpos[:] = self.d.qpos
        for s in SIDES:
            self._ik(s)
            self.d.ctrl[self.arm_act[s]] = self.q_cmd[s]

    def step(self, dt):
        for _ in range(max(1, round(dt / self.m.opt.timestep))):
            self.d.qfrc_applied[self.comp_v] = self.d.qfrc_bias[self.comp_v]
            mujoco.mj_step(self.m, self.d)

    def log_poses(self):
        p, R = self.ee_pose(self.d)
        logging.info("---- capture ----")
        for s in SIDES:
            joints = np.rad2deg(self.d.qpos[self.arm_q[s]])
            logging.info("  %-5s joints (deg) : %s", s, np.array2string(joints, precision=2, suppress_small=True))
            logging.info("  %-5s ee xyz (m)   : %s", s, np.array2string(p[s], precision=4, suppress_small=True))
            logging.info("  %-5s ee quat xyzw : %s", s,
                         np.array2string(helper.mat_to_quat(R[s]), precision=4, suppress_small=True))
            logging.info("  %-5s finger gap   : %.1f mm (%s)", s, self.finger_gap(s) * 1000,
                         "closed" if self.closed[s] else "open")


# ── input sources ─────────────────────────────────────────────────────────────────────
def _pad_input(selected=("right",), **kw):
    base = dict(selected=selected, selection_changed=False, capture=False, start=False, back=False,
                clear=False, grip_toggle=(), direction=None, yaw=None)
    base.update(kw)
    return joystick.PadInput(**base)


class DemoPad:
    """Scripted input so the loop can be checked without a pad (and without a display)."""

    SCRIPT = [
        (1.0, dict(grip_toggle=("right", "left"))),                 # close both
        (2.5, dict(grip_toggle=("right",))),                        # open right
        (3.0, dict(direction=np.array([1.0, 0.0, 0.0]))),           # right +x
        (3.5, dict(direction=np.array([1.0, 0.0, 0.0]))),
        (4.0, dict(direction=np.array([0.0, 0.0, 1.0]))),           # right +z
        (4.5, dict(yaw=1.0)),
        (5.0, dict(capture=True)),
        (6.0, dict(grip_toggle=("left",))),                         # open left
        (6.5, dict(back=True)),
        (8.0, dict(capture=True)),
    ]
    END = 8.5

    def __init__(self):
        self.i = 0
        self.selected = ("right",)

    def poll(self, t):
        if self.i < len(self.SCRIPT) and t >= self.SCRIPT[self.i][0]:
            kw = self.SCRIPT[self.i][1]
            self.i += 1
            return _pad_input(self.selected, **kw)
        return _pad_input(self.selected)

    def done(self, t):
        return t >= self.END

    def close(self):
        pass


class LivePad:
    def __init__(self):
        self.pad = joystick.Gamepad()

    def poll(self, t):
        return self.pad.poll()

    def done(self, t):
        return False

    def close(self):
        self.pad.close()


# ── main loop ─────────────────────────────────────────────────────────────────────────
def handle(sim, inp):
    if inp.selection_changed:
        logging.info("Controlling %s.", joystick.selection_name(inp.selected))
    if inp.capture:
        sim.log_poses()
    if inp.back:
        sim.go_ready()
    for side in inp.grip_toggle:
        sim.toggle_grip(side)
    if not inp.idle:
        delta = None if inp.direction is None else inp.direction * STEP_SIZE
        yaw = None if inp.yaw is None else inp.yaw * YAW_STEP
        sim.jog(inp.selected, delta, yaw)


def report_demo(sim):
    p, _ = sim.ee_pose(sim.d)
    for s in SIDES:
        logging.info("%s: tracking error %.1f mm, finger gap %.1f mm", s,
                     np.linalg.norm(p[s] - sim.cmd[s]["p"]) * 1000, sim.finger_gap(s) * 1000)


def main(args):
    sim = Sim(objects=not args.no_objects)
    source = DemoPad() if args.demo else LivePad()
    running = [True]

    def _stop(signum, frame):
        running[0] = False

    signal.signal(signal.SIGINT, _stop)

    viewer = None
    if not args.headless:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(sim.m, sim.d)
        viewer.cam.lookat[:] = [0.4, 0.0, 0.9]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 2.6, 200.0, -20.0

    logging.info("MuJoCo teleop running (%s). LT/RT toggle grippers.", "demo" if args.demo else "gamepad")
    wall0 = time.perf_counter()
    finished = False
    while running[0] and (viewer is None or viewer.is_running()):
        t = sim.d.time
        if not finished and source.done(t):
            finished = True
            report_demo(sim)
            if viewer is None:
                break
            # With a viewer, keep simulating (holding the last pose) until it is closed,
            # so the result can still be looked at and the scene poked with the mouse.
            logging.info("Demo finished. Close the viewer window (or Ctrl+C) to exit.")
        handle(sim, _pad_input() if finished else source.poll(t))
        sim.control(CONTROL_DT)
        sim.step(CONTROL_DT)
        if viewer is not None:
            viewer.sync()
            ahead = sim.d.time - (time.perf_counter() - wall0)
            if ahead > 0:
                time.sleep(ahead)

    if viewer is not None:
        viewer.close()
    source.close()
    logging.info("Done.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="95_mujoco_teleop")
    parser.add_argument("--no-objects", action="store_true", help="Leave out rby1-sim/scene/custom/objects.xml")
    parser.add_argument("--demo", action="store_true", help="Scripted input instead of a gamepad")
    parser.add_argument("--headless", action="store_true", help="No viewer (as fast as possible)")
    parser.add_argument("--probe", action="store_true", help="Print pad axis/button indices and exit")
    args = parser.parse_args()
    if args.probe:
        joystick.probe(joystick.open_pad())
    else:
        main(args)
