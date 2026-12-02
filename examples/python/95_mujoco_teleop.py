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
#   base   : free, standing on its own wheels. The right stick's Y axis drives it
#            forward and back and the D-pad's left/right turns it, because the arms
#            alone cannot reach across the table.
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
#   A (held)           : fine steps, 5 mm instead of 2 cm (and a finer wrist step)
#   Right stick X      : one wrist-yaw step per push
#   Right stick Y      : drive the base forward / back (held, not stepped)
#   D-pad left / right : turn the base on the spot
#   L / R / L+R        : control RIGHT / LEFT / BOTH arms
#   RT                 : toggle the selected arm's gripper open<->closed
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

# Torso held through the whole session (the pad drives only the arms). Same ready pose
# as the real robot used for the 2026-12-01 KIMM collection (00_helper.py READY_*), so
# the sim starts where every recorded episode started and logged joints replay as-is.
# The table in custom/objects.xml is set to the height that pose worked at (written by
# 96_mujoco_replay.py prepare from the logged grasps).
# (Before, the torso crouched at 55/-110/55 for a 0.6 m table.)
READY_TORSO = helper.READY_TORSO
READY_ARM = {"right": helper.READY_RIGHT_ARM, "left": helper.READY_LEFT_ARM}

GRIP_OPEN, GRIP_CLOSED = 0.05, 0.0
GRIP_FORCE = 60.0       # N, per hand

CAM_NAME = "gripper_cam_r"   # the D405 added by _GRIPPER_CAM
CAM_W, CAM_H = 640, 360      # 16:9, as the D405 streams
CAM_FPS = 15                 # the viewer stays at 100 Hz; only this window is throttled

DRIVE_SPEED = 0.25      # m/s at full stick
DRIVE_ACCEL = 0.35      # m/s^2 ramp on the wheel command: stepping straight to full speed
                        # pitches the body back on its casters and the wheels break traction
TURN_RATE = 0.7         # rad/s at full D-pad
WHEEL_RADIUS = 0.10     # wheel_r / wheel_l sit at z = 0.1 on a flat floor
HALF_TRACK = 0.265      # their y offset from the base centreline
WHEEL_SIGN = -1.0       # both wheel joints spin about -y, so one sign suits both

CONTROL_DT = 0.01       # 100 Hz control / render
STEP_SIZE = 0.02        # m per push
FINE_STEP = 0.002       # m per push while A is held. The fuse is 19.4 mm wide and the pads
                        # have to land within about 2 mm of its centre, which a 20 mm grid
                        # cannot hit; the grasp height is a ~3 mm window for the same reason.
FINE_YAW = 0.03         # rad per push while A is held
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
# An Intel RealSense D405 on the right wrist, bolted to the side of the gripper housing
# and pointing exactly where the gripper points (a MuJoCo camera looks down its own -Z, and
# the EE body's -Z is the direction the fingers close towards). 58 deg vertical by 16:9 is
# the D405's own 87 x 58 deg field; its useful depth range is roughly 7 to 50 cm.
# The housing is a visual-only box (42 x 42 x 23 mm, the real one's size): giving it
# collision would change the grasps that were tuned without it.
# Two caster balls under the back of the base. Unwelded, the robot stands on its two
# drive wheels (x +0.228) and on a flat pad of the base shell at x -0.28 -- and that pad
# drags: it carries 570 N at friction 1.0, so the wheels just spin and the base crawls at
# a third of the commanded speed. The real base rolls on casters there, so put two
# low-friction balls 1 mm below the pad and let them carry that load instead. Lower
# than that and they lift the drive wheels: at 3 mm the wheels left the ground
# altogether once the body pitched back under acceleration, and spun in the air.
_BASE_CASTERS = [(
    '<include file="./assets/base/geoms.xml" />',
    '<include file="./assets/base/geoms.xml" />'
    '<geom name="caster_l" type="sphere" size="0.02" pos="-0.277 0.083 0.0173" mass="0"'
    ' friction="0.05 0.005 0.0001" rgba="0.2 0.2 0.2 1" group="3" contype="1" conaffinity="1"/>'
    '<geom name="caster_r" type="sphere" size="0.02" pos="-0.277 -0.083 0.0173" mass="0"'
    ' friction="0.05 0.005 0.0001" rgba="0.2 0.2 0.2 1" group="3" contype="1" conaffinity="1"/>',
)]

# D405 on the side of each gripper body, 45 mm off its axis (EE frame y; the fingers open
# along x), lens 40 mm below the EE body origin -- right hand at -y, left hand at +y. Like
# the real robot, the camera is tilted CAM_TILT_DEG toward the gripper: turned about its
# own x axis so the view leans back toward the fingers. The housing and lens turn with it
# (they hang off the same body, pivoting at the lens).
CAM_TILT_DEG = 15.0


def _d405(side, name, resolution, y=-0.045):
    """y: which side of the gripper body the camera sits on (EE frame). The tilt always
    leans the view back toward the gripper axis."""
    h = np.radians(CAM_TILT_DEG) / 2 * (1 if y < 0 else -1)
    return (
        f'<body name="d405_{side}" pos="0 {y} -0.040" quat="{np.cos(h):.6f} {np.sin(h):.6f} 0 0">'
        # A body needs some mass; keep it negligible so the arm's dynamics stay as before.
        '<inertial pos="0 0 0" mass="1e-6" diaginertia="1e-12 1e-12 1e-12"/>'
        f'<camera name="{name}" pos="0 0 0" fovy="58" resolution="{resolution}"/>'
        '<geom type="box" size="0.021 0.0115 0.021" pos="0 0 0.024" mass="0"'
        ' rgba="0.11 0.12 0.14 1" group="2" contype="0" conaffinity="0"/>'
        '<geom type="cylinder" size="0.005 0.0005" pos="0 0 0.0025" quat="0.7071 0.7071 0 0"'
        ' mass="0" rgba="0.1 0.25 0.45 1" group="2" contype="0" conaffinity="0"/>'
        '</body>'
    )


_GRIPPER_CAM = [(
    '<body name="EE_BODY_R" pos="0 0 -0.1261">',
    '<body name="EE_BODY_R" pos="0 0 -0.1261">' + _d405("r", "gripper_cam_r", "640 360"),
), (
    # The left hand's D405, the one the KIMM data was recorded with (640x480 colour).
    # EE_BODY_L's frame matches EE_BODY_R's, but on the real robot this camera sits on the
    # opposite side of the gripper from the right one: +y.
    '<body name="EE_BODY_L" pos="0 0 -0.1261">',
    '<body name="EE_BODY_L" pos="0 0 -0.1261">' + _d405("l", "gripper_cam_l", "640 480", y=0.045),
)]

# D455 overview camera on the front of the head (link_head_2), looking straight ahead and
# down at the workspace, like the "front" camera of the KIMM data (640x480 colour). With
# the head joints at 0 and the KIMM ready torso (which leans the head 20 deg forward) it
# looks 75 deg below horizontal, centred on x 0.42 m at table height. Vertical fov 65 deg
# (the D455 colour sensor's), so about 81 deg across at 4:3. Housing 124 x 29 x 26 mm.
_HEAD_CAM = [(
    '<include file="./assets/NECK_2/geoms.xml" />',
    '<include file="./assets/NECK_2/geoms.xml" />'
    '<body name="d455_head" pos="0.045 0 0.020" xyaxes="0 -1 0 0.82068 0 0.57139">'
    '<inertial pos="0 0 0" mass="1e-6" diaginertia="1e-12 1e-12 1e-12"/>'
    '<camera name="overview_cam" pos="0 0 0" fovy="65" resolution="640 480"/>'
    '<geom type="box" size="0.062 0.0145 0.013" pos="0 0 0.013" mass="0"'
    ' rgba="0.11 0.12 0.14 1" group="2" contype="0" conaffinity="0"/>'
    '</body>',
)]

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
    for old, new in _LEFT_FINGER_FIX + _FINGER_PAD + _GRIPPER_CAM + _HEAD_CAM + _BASE_CASTERS:
        if old not in xml:
            raise RuntimeError(f"rby1_v1.2.xml changed, finger patch no longer applies: {old}")
        xml = xml.replace(old, new)
    path = os.path.join(tmp, "rby1_v1.2_patched.xml")
    with open(path, "w") as f:
        f.write(xml)
    return path


def build_scene(objects=True, collider="coacd"):
    """Write the scene wrapper to a temp dir and return its path.

    The temp dir mirrors the sim container's models/rby1a/mujoco: scene, robot file,
    assets/ and custom/ side by side, so every relative path inside resolves as it does
    there. (MuJoCo 3.2 mis-resolves nested relative includes across directories.)
    """
    tmp = tempfile.mkdtemp(prefix="rby1_mujoco_")
    robot_xml = _patched_robot(tmp)
    include_objects = ""
    if objects:
        # Three ways to collide the same two parts, because MuJoCo turns a mesh geom into
        # its convex hull: the case's pockets and the fuse's holes fill in, so the fuse
        # cannot go into the case at all.
        #   objects_coacd.xml  the default: the case as ~500 convex pieces from CoACD, the
        #                      fuse as one sdf geom (pieces let the grip slip). 13 s to
        #                      start, 2.4x real time, and the fuse drops into most pockets
        #   objects_sdf.xml    both meshes exact through the sdf plugin: every pocket, but
        #                      80 s to bake at every start and 1.9x real time
        #   objects.xml        hull / box, instant and 6.5x, nothing to insert into; this
        #                      is also the file the sim container reads
        order = {"coacd": ("objects_coacd.xml", "objects.xml"),
                 "sdf": ("objects_sdf.xml", "objects.xml"),
                 "convex": ("objects.xml",)}[collider]
        name = next((n for n in order if os.path.isfile(os.path.join(CUSTOM_DIR, n))), None)
        if name:
            os.symlink(CUSTOM_DIR, os.path.join(tmp, "custom"))
            include_objects = f'<include file="./custom/{name}"/>'
            logging.info("Objects: %s%s", name,
                         " -- baking the SDF colliders, ~80 s" if name.endswith("_sdf.xml") else "")

    pos = lambda j: f'<position name="{j}_act" joint="{j}" kp="4000" kv="400" inheritrange="1"/>'
    servos = "\n".join(pos(j) for j in TORSO + ARM["right"] + ARM["left"] + HEAD)
    grips = "\n".join(
        f'<position name="{side}_grip_act" joint="{FINGER[side]}" kp="1000" kv="100" '
        f'ctrlrange="{GRIP_CLOSED} {GRIP_OPEN}" forcelimited="true" forcerange="-{GRIP_FORCE} {GRIP_FORCE}"/>'
        for side in SIDES
    )
    xml = f"""<mujoco model="rby1a_local">
  <!-- 컨테이너 씬(model_v1.2.xml)은 timestep 0.002 / CG 30 / tolerance 1e-6 이지만, 여기선
       손가락으로 작고 가벼운 물체를 꽉 쥐기 때문에 그 설정으로는 접촉이 터진다 (QACC 에
       NaN, 보통 퓨즈의 free joint 회전축에서). 아래 설정으로 harsh 시나리오 peak |qacc| 가
       6.8e4 -> 4e3 으로 떨어진다.
       solver 도 CG -> Newton 이다. CG 100 번으로는 접촉이 몇 개만 늘어도 (베이스 캐스터
       두 개를 넣은 것만으로) 쥔 물체가 다시 빠져나갔다. CG 300 이면 잡히지만 실시간 1.1배
       까지 느려지고, Newton 100 은 잡히면서 1.9배다.
       impratio: 마찰 구속의 임피던스를 법선 대비 몇 배로 둘지. 기본값 1 이면 쥔 물체가
       초당 2~3 mm 씩 스르륵 빠져나온다 (미끄러지는 게 아니라 구속이 물러서 생기는 크리프).
       10 이면 멈춘다. 20 까지 올리면 손가락이 물체를 뚫고 닫히면서 불안정해진다. -->
  <option timestep="0.001" solver="Newton" iterations="100" tolerance="1e-8" impratio="10"/>
  <default>
    <default class="visual"><geom group="2" type="mesh" contype="0" conaffinity="0"/></default>
    <default class="collision"><geom group="3" type="mesh" contype="1" conaffinity="0"/></default>
    <default class="in-model-collision"><geom group="2" contype="0" conaffinity="0" rgba="0.3 0 0 0.0"/></default>
  </default>
  <include file="{robot_xml}"/>
  {include_objects}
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
    def __init__(self, objects=True, collider="coacd"):
        self.m = mujoco.MjModel.from_xml_path(build_scene(objects, collider))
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
        self.wheel_act = (self.aid("left_wheel_act"), self.aid("right_wheel_act"))
        self.base = m.body("base").id
        self.drive_v = 0.0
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
    def base_pose(self):
        """Where the base has driven to: (position, rotation) in the world."""
        return self.d.xpos[self.base].copy(), self.d.xmat[self.base].reshape(3, 3).copy()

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

    def drive(self, forward, turn):
        """Differential drive from two held stick values in -1..1.

        Zero commands still go through: the velocity servos then actively hold the wheels
        still, which is what keeps the base from rolling away when an arm pushes on it.
        """
        want = float(forward) * DRIVE_SPEED
        step = DRIVE_ACCEL * CONTROL_DT
        self.drive_v += np.clip(want - self.drive_v, -step, step)
        v = self.drive_v
        w = float(turn) * TURN_RATE
        left = (v + w * HALF_TRACK) / WHEEL_RADIUS
        right = (v - w * HALF_TRACK) / WHEEL_RADIUS
        self.d.ctrl[list(self.wheel_act)] = (WHEEL_SIGN * left, WHEEL_SIGN * right)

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
        # The goals are kept in the base frame, not the world: the ready pose was captured
        # with the base at the origin, so driving the robot carries its whole workspace
        # along instead of leaving the commanded pose behind on the floor.
        base_p = k.xpos[self.base]
        base_R = k.xmat[self.base].reshape(3, 3)
        target_p = base_p + base_R @ self.cmd[side]["p"]
        target_R = base_R @ self.origin[side][1] @ helper.rot_z(self.cmd[side]["yaw"])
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
        base_p, base_R = self.base_pose()
        logging.info("---- capture ----")
        logging.info("  base  xy (m)       : [%.3f %.3f]  heading %.1f deg", base_p[0], base_p[1],
                     np.degrees(np.arctan2(base_R[1, 0], base_R[0, 0])))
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
                clear=False, grip_toggle=(), direction=None, yaw=None, drive=(0.0, 0.0))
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


class CameraWindow:
    """Live colour view from the wrist D405, in its own OpenCV window.

    Separate from the MuJoCo viewer, which keeps the scene camera. Rendering is throttled
    to CAM_FPS -- the physics and the viewer stay at 100 Hz, and one 640x360 offscreen
    render every 67 ms is all this costs.
    """

    TITLE = "D405 right gripper"

    def __init__(self, m):
        import cv2

        self.cv2 = cv2
        self.colour = mujoco.Renderer(m, CAM_H, CAM_W)
        self.next_at = 0.0
        self.closed = False

    def update(self, d):
        if self.closed or d.time < self.next_at:
            return
        self.next_at = d.time + 1.0 / CAM_FPS
        self.colour.update_scene(d, camera=CAM_NAME)
        self.cv2.imshow(self.TITLE, np.ascontiguousarray(self.colour.render()[:, :, ::-1]))
        if self.cv2.waitKey(1) == 27:        # Esc closes the window, not the run
            self.close()

    def close(self):
        if not self.closed:
            self.closed = True
            try:
                self.cv2.destroyWindow(self.TITLE)
                self.cv2.waitKey(1)
            except Exception:
                pass


# ── main loop ─────────────────────────────────────────────────────────────────────────
def handle(sim, inp):
    sim.drive(*getattr(inp, "drive", (0.0, 0.0)))
    if inp.selection_changed:
        logging.info("Controlling %s.", joystick.selection_name(inp.selected))
    if inp.capture:
        sim.log_poses()
    if inp.back:
        sim.go_ready()
    for side in inp.grip_toggle:
        sim.toggle_grip(side)
    fine = bool(getattr(inp, "fine", False))
    if fine != getattr(handle, "_fine", False):
        handle._fine = fine
        step, turn = (FINE_STEP, FINE_YAW) if fine else (STEP_SIZE, YAW_STEP)
        logging.info("Steps: %s, %.0f mm / %.1f deg", "fine (A held)" if fine else "normal",
                     step * 1000, np.degrees(turn))
    if not inp.idle:
        step = FINE_STEP if fine else STEP_SIZE
        turn = FINE_YAW if fine else YAW_STEP
        delta = None if inp.direction is None else inp.direction * step
        yaw = None if inp.yaw is None else inp.yaw * turn
        sim.jog(inp.selected, delta, yaw)


def report_demo(sim):
    p, _ = sim.ee_pose(sim.d)
    base_p, base_R = sim.base_pose()
    for s in SIDES:
        want = base_p + base_R @ sim.cmd[s]["p"]     # the goal is kept in the base frame
        logging.info("%s: tracking error %.1f mm, finger gap %.1f mm", s,
                     np.linalg.norm(p[s] - want) * 1000, sim.finger_gap(s) * 1000)


def main(args):
    sim = Sim(objects=not args.no_objects, collider=args.collider)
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

    cam_window = None
    if viewer is not None and not args.no_camera:
        cam_window = CameraWindow(sim.m)
        logging.info("Wrist camera window open (Esc in it closes the window, not the run).")

    logging.info("MuJoCo teleop running (%s). RT toggles the selected gripper.", "demo" if args.demo else "gamepad")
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
            if cam_window is not None:
                cam_window.update(sim.d)
            ahead = sim.d.time - (time.perf_counter() - wall0)
            if ahead > 0:
                time.sleep(ahead)

    if cam_window is not None:
        cam_window.close()
    if viewer is not None:
        viewer.close()
    source.close()
    logging.info("Done.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="95_mujoco_teleop")
    parser.add_argument("--no-objects", action="store_true", help="Leave out rby1-sim/scene/custom/objects.xml")
    parser.add_argument("--collider", choices=("coacd", "sdf", "convex"), default="coacd",
                        help="Collision shapes: coacd pieces + sdf fuse (default, 13 s to start), "
                             "exact sdf for both (80 s), or plain convex hulls (instant, "
                             "nothing to insert into)")
    parser.add_argument("--convex", dest="collider", action="store_const", const="convex",
                        help="Shorthand for --collider convex")
    parser.add_argument("--sdf", dest="collider", action="store_const", const="sdf",
                        help="Shorthand for --collider sdf")
    parser.add_argument("--demo", action="store_true", help="Scripted input instead of a gamepad")
    parser.add_argument("--headless", action="store_true", help="No viewer (as fast as possible)")
    parser.add_argument("--no-camera", action="store_true",
                        help="Do not open the wrist camera window")
    parser.add_argument("--probe", action="store_true", help="Print pad axis/button indices and exit")
    args = parser.parse_args()
    if args.probe:
        joystick.probe(joystick.open_pad())
    else:
        main(args)
