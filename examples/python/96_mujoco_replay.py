"""Replay the 2026-12-01 KIMM left-arm episodes in MuJoCo and check the virtual assembly.

The real robot logged the left arm's joint angles (joints_*.npy) and the gripper
(motions_*.npy, column 7). Replaying those joints in the sim reproduces the arm exactly;
what the log does not contain is where the table, the case and the fuse were. This
script works them out from the motion itself and then replays every episode.

    python 96_mujoco_replay.py prepare          # 1) table, case, per-episode fuse pose
    python 96_mujoco_replay.py run --all        # 2) replay all, write results csv
    python 96_mujoco_replay.py run --episode 20261201_131907 --viewer
    python 96_mujoco_replay.py run --episode 20261201_131907 --video out.mp4

(On Windows go through windows\\run_mujoco_replay.cmd, which fixes the symlinks.)

How the scene is derived (all positions are the SIM forward kinematics of the logged
joints, not motions_*.npy: the same joints land the hand 1-2 cm differently on the
real robot and in this model, and the replay drives joints)
  events    grasp   = first frame the gripper reads > 0.5 (the arm is still then)
            release = last frame before it drops back below 0.5
  table     top = the LOWEST fingertip height over all grasp frames, so no episode's
            fingers end up inside the table (the spread is about 8 mm).
  case      fixed at CASE_XY / CASE_YAW_DEG (stud at world (357.1, 84.7) mm). The fuse
            seat is case-local (34.2, -93.6) mm, 25.4 mm from the stud at y -119.0 (the
            fuse's holes are 50.8 mm apart; the other one lands over the slot near y -66).
            --case-auto instead puts the seat under the mean release point.
  plate     the fixture plate under the case, PLATE_HEIGHT (38 mm). --plate-auto: as high
            as it has to be for the fuse, where the hand held it at release, to be down
            on the pin.
  fuse      held rigidly from grasp to release. Closing fingers centre it, so across the
            fingers it sits at 0 and square to them; ALONG the fuse the grip point is the
            same at both moments. At release the fuse is seated (known), which gives
            that along-the-fuse offset; rotated by the gripper yaw at grasp and added
            to the hand there it gives the fuse's xy on the table, and its yaw is the
            fingers' opening direction + 90 deg. z is the table top + half its thickness.
            GRIP_SHIFT (1 mm) then moves the grip point further from the stud.

Defaults reproduce the 2026-12-02 setting: `prepare` with no options, then `run --all`.
"""

import argparse
import csv
import glob
import importlib
import json
import logging
import os
import re
import subprocess
import sys
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
teleop = importlib.import_module("95_mujoco_teleop")
helper = teleop.helper

REPO = teleop.REPO
CUSTOM_DIR = teleop.CUSTOM_DIR
SCENE_FILES = ("objects.xml", "objects_coacd.xml", "objects_sdf.xml")
DEFAULT_DATASET = os.path.join(REPO, "windows", "dataset-kimm-rby1-for-mujoco")
SETUP_NAME = "replay_setup.json"

# Fuse seat in the case's own frame, measured off the STL height maps: one fuse hole goes
# over the stud at (34.2, -119.0) mm, the other over the slot centred near (34.1, -65.7)
# mm (lower-case-assy-kimm-config.stl). The fuse (models/fuse-50.8.stl) has its holes
# 50.8 mm apart, so its centre sits 25.4 mm from the stud. (The first fuse STL had them
# 56.0 mm apart, as had the original CAD's two pins.) The long axis lies along the case's y.
STUD_LOCAL = np.array([0.03424, -0.11903])
HOLE_FROM_CENTRE = 0.0254
POCKET_LOCAL = STUD_LOCAL + np.array([0.0, HOLE_FROM_CENTRE])
# Settled 2026-12-02 (102/150 assembled, see MUJOCO_REPLAY_2026-12-02.md):
# Where the case stands (centre xy in m, yaw in deg). Derived once from the release poses
# (the mean release point over the fuse centre, with the first fuse STL's 28 mm hole
# offset), then moved +1 mm in x by trial: the stud is at (357.1, 84.7) mm.
CASE_XY = (0.39609, -0.03281)
CASE_YAW_DEG = 182.3179
# Cameras saved by `run --images`, with the file prefixes of the real data:
# left-gripper D405 (95_mujoco_teleop.py _GRIPPER_CAM) and head D455 overview (_HEAD_CAM).
IMAGE_CAMS = (("gripper_cam_l", "imgs"), ("overview_cam", "front_imgs"))
IMAGE_W, IMAGE_H = 640, 480
PLATE_HEIGHT = 0.038        # fixture plate under the case at KIMM (about 4 cm), tuned by trial
GRIP_SHIFT = 0.001           # grip 1 mm further from the stud than the release implies
POCKET_LONG_AXIS_LOCAL = np.pi / 2
CASE_HALF_Z = 0.0289
FUSE_HALF_Z = 0.004958
TABLE_CLEARANCE = 0.0005     # top sits this far below the lowest fingertip
TABLE_HALF = (0.25, 0.35, 0.015)
TABLE_FRONT_X = 0.27         # the torso reaches x 0.14 at table height, the base x 0.25 below it
PLATE_HALF_XY = (0.106, 0.140)   # fixture plate under the case: its footprint + 1 cm
TABLE_LEGS = {"fl": (0.15, 0.32), "fr": (0.15, -0.32), "bl": (-0.15, 0.32), "br": (-0.15, -0.32)}
GRIP_ON = 0.5                # measured gripper reading that counts as closed

# Success: final fuse pose against the seated pose.
OK_XY, OK_Z, OK_YAW = 0.003, 0.003, np.radians(5)


# ── data ─────────────────────────────────────────────────────────────────────────────
def episodes(dataset):
    return sorted(os.path.basename(f)[7:-4] for f in glob.glob(os.path.join(dataset, "joints_*.npy")))


def load(dataset, ts):
    j = np.load(os.path.join(dataset, f"joints_{ts}.npy"))
    m = np.load(os.path.join(dataset, f"motions_{ts}.npy"))
    t = None
    path = os.path.join(dataset, f"times_{ts}.csv")
    if os.path.isfile(path):
        with open(path) as f:
            t = np.array([float(r["sample_wall"]) for r in csv.DictReader(f)])
    if t is None or len(t) != len(j) or np.any(np.diff(t) <= 0):
        t = np.arange(len(j)) / 30.0
    return j[:, :7], m[:, 7], t - t[0]


def grip_events(g):
    closed = g > GRIP_ON
    c = int(np.argmax(closed))
    if not closed[c]:
        raise ValueError("gripper never closes")
    after = np.where(~closed[c:])[0]
    r = c + (int(after[0]) - 1 if len(after) else len(g) - 1 - c)
    return c, r


def wrap_half(a):
    """Angle modulo 180 deg into (-90, 90]: the fuse looks the same turned half a turn."""
    return (a + np.pi / 2) % np.pi - np.pi / 2


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


# ── sim helpers ──────────────────────────────────────────────────────────────────────
class Hand:
    """Forward kinematics of the left hand on scratch data: pad centre, opening direction, lowest point."""

    def __init__(self, sim):
        m = self.m = sim.m
        self.sim = sim
        self.d = mujoco.MjData(m)
        self.q0 = sim.d.qpos.copy()
        # Both fingers: l1 mirrors the driven l2 through an equality constraint, which
        # kinematics alone does not apply.
        self.finger_q = m.jnt_qposadr[m.joint("gripper_finger_l2").id]
        self.finger_q_mirror = m.jnt_qposadr[m.joint("gripper_finger_l1").id]
        fingers = {m.body(b).id for b in teleop.FINGER_PAIR["left"]}
        self.pads = [i for i in range(m.ngeom)
                     if m.geom_bodyid[i] in fingers and m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX]
        self.finger_geoms = [i for i in range(m.ngeom) if m.geom_bodyid[i] in fingers and m.geom_contype[i]]

    def at(self, q):
        d = self.d
        d.qpos[:] = self.q0
        d.qpos[self.sim.arm_q["left"]] = q
        d.qpos[self.finger_q] = teleop.GRIP_OPEN
        d.qpos[self.finger_q_mirror] = -teleop.GRIP_OPEN
        mujoco.mj_kinematics(self.m, d)
        pad = np.mean([d.geom_xpos[i] for i in self.pads], axis=0)
        a, b = (d.body(n).xpos for n in teleop.FINGER_PAIR["left"])
        return pad, float(np.arctan2(b[1] - a[1], b[0] - a[0])), self._lowest()

    def _lowest(self):
        m, d, z = self.m, self.d, []
        for i in self.finger_geoms:
            R = d.geom_xmat[i].reshape(3, 3)
            if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH:
                k = m.geom_dataid[i]
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
            else:
                v = np.array([[x, y, w] for x in (-1, 1) for y in (-1, 1) for w in (-1, 1)]) * m.geom_size[i]
            z.append((v @ R.T + d.geom_xpos[i])[:, 2].min())
        return float(min(z))


def fuse_qadr(m):
    return m.jnt_qposadr[m.joint("lline_fuse_free").id], m.jnt_dofadr[m.joint("lline_fuse_free").id]


def fuse_pose(d, m):
    a, _ = fuse_qadr(m)
    p = d.qpos[a:a + 3].copy()
    w, x, y, z = d.qpos[a + 3:a + 7]
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    return p, yaw, tilt


def set_fuse(d, m, xyz, yaw):
    a, v = fuse_qadr(m)
    d.qpos[a:a + 3] = xyz
    d.qpos[a + 3:a + 7] = [np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
    d.qvel[v:v + 6] = 0


# ── scene files ──────────────────────────────────────────────────────────────────────
def _set_attr(tag, name, value):
    return re.sub(rf'\b{name}="[^"]*"', f'{name}="{value}"', tag) if f'{name}="' in tag \
        else tag.replace(">", f' {name}="{value}">', 1) if tag.endswith(">") and not tag.endswith("/>") \
        else tag[:-2].rstrip() + f' {name}="{value}"/>'


def _edit(xml, pattern, **attrs):
    hits = list(re.finditer(pattern, xml, flags=re.S))
    if len(hits) != 1:
        raise RuntimeError(f"{pattern}: {len(hits)} matches")
    tag = hits[0].group(0)
    for k, v in attrs.items():
        tag = _set_attr(tag, k, v)
    return xml[:hits[0].start()] + tag + xml[hits[0].end():]


def f3(v):
    return " ".join(f"{x:.5f}".rstrip("0").rstrip(".") if abs(x) > 1e-9 else "0" for x in v)


def _plate(xml, setup):
    """The fixture plate the socket sat on at KIMM: a box under the case, same footprint + 1 cm."""
    xml = re.sub(r'[ \t]*<!-- socket_plate:.*?</body>\n\n?', "", xml, flags=re.S)
    h = setup["plate_height"]
    if h <= 0:
        return xml
    cyaw = setup["case_yaw"]
    x, y, _ = setup["case_pos"]
    block = (
        f'    <!-- socket_plate: 케이스를 받치는 고정 판 (KIMM). 높이는 96_mujoco_replay.py prepare 가\n'
        f'         놓는 순간의 손 높이에서 계산한다 (퓨즈가 그때 핀에 끼워져 있도록). -->\n'
        f'    <body name="socket_plate" pos="{f3([x, y, setup["table_top"] + h / 2])}" '
        f'quat="{f3([np.cos(cyaw / 2), 0, 0, np.sin(cyaw / 2)])}">\n'
        f'      <geom name="socket_plate_geom" type="box" size="{f3([*PLATE_HALF_XY, h / 2])}" '
        f'rgba="0.6 0.6 0.62 1" contype="1" conaffinity="1" condim="3" friction="1 0.005 0.0001"/>\n'
        f'    </body>\n'
    )
    # Before the case body, and before the comment that sits directly on top of it.
    body = re.search(r'<body name="lline_case"', xml).start()
    at = xml.rfind("\n", 0, body) + 1
    k = xml.rfind("<!--", 0, at)
    if k != -1 and xml[xml.find("-->", k) + 3:at].strip() == "":
        at = xml.rfind("\n", 0, k) + 1
    return xml[:at] + block + "\n" + xml[at:]


def write_scene(setup):
    top = setup["table_top"]
    tx = setup["table_x"]
    leg_h = (top - 2 * TABLE_HALF[2]) / 2
    cyaw = setup["case_yaw"]
    fz = setup["fuse_default"]
    for name in SCENE_FILES:
        path = os.path.join(CUSTOM_DIR, name)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as f:
            xml = f.read()
        xml = _edit(xml, r'<body name="table"[^>]*>', pos=f3([tx, 0, 0]))
        xml = _edit(xml, r'<geom name="table_top"[^>]*?/>', pos=f3([0, 0, top - TABLE_HALF[2]]))
        for leg, (lx, ly) in TABLE_LEGS.items():
            xml = _edit(xml, rf'<geom name="table_leg_{leg}"[^>]*?/>', size=f3([0.02, 0.02, leg_h]),
                        pos=f3([lx, ly, leg_h]))
        xml = _plate(xml, setup)
        xml = _edit(xml, r'<body name="lline_case"[^>]*>', pos=f3(setup["case_pos"]),
                    quat=f3([np.cos(cyaw / 2), 0, 0, np.sin(cyaw / 2)]))
        xml = _edit(xml, r'<body name="lline_fuse"[^>]*>', pos=f3(fz["pos"]),
                    quat=f3([np.cos(fz["yaw"] / 2), 0, 0, np.sin(fz["yaw"] / 2)]))
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(xml)
        logging.info("Wrote %s", path)


# ── prepare ──────────────────────────────────────────────────────────────────────────
def seat_drop(collider, setup):
    """Drop the fuse straight onto the pins in the collider scene; return where it settles."""
    sim = teleop.Sim(collider=collider)
    pin_top = setup["case_pos"][2] + 0.0202   # the taller pin, 20.15 mm above the case centre
    set_fuse(sim.d, sim.m, [*setup["seat_xy"], pin_top + 0.003], setup["seat_yaw"])
    mujoco.mj_forward(sim.m, sim.d)
    for _ in range(150):
        sim.step(teleop.CONTROL_DT)
    return fuse_pose(sim.d, sim.m)


def prepare(args):
    names = episodes(args.dataset)
    if not names:
        raise SystemExit(f"No joints_*.npy in {args.dataset}")
    sim = teleop.Sim(objects=False)
    hand = Hand(sim)

    ev = []
    for ts in names:
        q, g, _ = load(args.dataset, ts)
        c, r = grip_events(g)
        pg, yg, low = hand.at(q[c])
        pr, yr, _ = hand.at(q[r])
        ev.append(dict(ts=ts, grasp=c, release=r, pg=pg, yg=yg, low=low, pr=pr, yr=yr))
    lows = np.array([e["low"] for e in ev])
    top = float(lows.min() - TABLE_CLEARANCE)
    logging.info("Fingertip height at grasp: min %.4f  median %.4f  max %.4f -> table top %.4f",
                 lows.min(), np.median(lows), lows.max(), top)

    # Case: fixed (CASE_XY / CASE_YAW_DEG, or --case-xy / --case-yaw). It does not depend
    # on the fuse: the socket did not move at KIMM. --case-auto puts the fuse seat under the
    # mean release point instead, turned to the hands' release yaw.
    if args.case_auto:
        pr_mean = np.mean([e["pr"][:2] for e in ev], axis=0)
        # At release the fingers open across the fuse, so its long axis is the opening + 90 deg.
        long_med = float(np.median([wrap_half(e["yr"] + np.pi / 2) for e in ev]))
        case_yaw = float(np.pi + wrap_half(long_med - (np.pi + POCKET_LONG_AXIS_LOCAL)))
        case_xy = pr_mean - rz(case_yaw) @ POCKET_LOCAL
    else:
        case_xy = np.array(args.case_xy, dtype=float)
        case_yaw = float(np.radians(args.case_yaw))
    seat_xy = case_xy + rz(case_yaw) @ POCKET_LOCAL
    seat_yaw = float(wrap_half(case_yaw + POCKET_LONG_AXIS_LOCAL))
    stud_xy = case_xy + rz(case_yaw) @ STUD_LOCAL
    logging.info("Case yaw %.2f deg, centre (%.4f, %.4f); seat at (%.4f, %.4f), fuse yaw %.2f deg",
                 np.degrees(case_yaw), *case_xy, *seat_xy, np.degrees(seat_yaw))

    # Fuse at grasp: the hand-to-fuse transform from release, applied at grasp.
    rows = []
    for e in ev:
        # Hand frame: x = the fingers' opening direction, y = along the fuse. Closing
        # fingers centre the fuse between them, so only y (where along the fuse it was
        # gripped) comes from the release; x is 0 and the fuse lies square to the fingers.
        off_release = rz(-e["yr"]) @ (seat_xy - e["pr"][:2])
        # --grip-center: ignore where along the fuse the release says it was gripped and
        # grip it at its centre (plus --grip-shift).
        off = np.array([0.0, 0.0 if args.grip_center else off_release[1]])
        # --grip-shift: grip that much further from the stud, i.e. the fuse centre that
        # much closer to the stud side of the hand. Which end of the fuse goes on the stud
        # comes from the release either way.
        stud_hand = rz(-e["yr"]) @ (stud_xy - e["pr"][:2])
        off[1] += args.grip_shift * np.sign(stud_hand[1] - off_release[1])
        xy = e["pg"][:2] + rz(e["yg"]) @ off
        yaw = float(wrap_half(e["yg"] + np.pi / 2))
        rows.append(dict(ts=e["ts"], grasp_frame=e["grasp"], release_frame=e["release"],
                         fuse_x=float(xy[0]), fuse_y=float(xy[1]), fuse_z=top + FUSE_HALF_Z, fuse_yaw_deg=float(np.degrees(yaw)),
                         grip_offset_mm=float(off[1] * 1000),
                         release_offset_across_mm=float(off_release[0] * 1000),
                         hand_grasp_x=float(e["pg"][0]), hand_grasp_y=float(e["pg"][1]), hand_grasp_yaw_deg=float(np.degrees(e["yg"])),
                         hand_release_x=float(e["pr"][0]), hand_release_y=float(e["pr"][1]), hand_release_z=float(e["pr"][2]),
                         hand_release_yaw_deg=float(np.degrees(e["yr"])), fingertip_low_grasp=e["low"],
                         # Fuse centre height at release: hand height + where the fuse sat in
                         # the hand at grasp (lying on the table then).
                         fuse_release_z=float(e["pr"][2] + (top + FUSE_HALF_Z - e["pg"][2]))))
    fx = np.array([[r["fuse_x"], r["fuse_y"]] for r in rows])
    fyaw = np.radians([r["fuse_yaw_deg"] for r in rows])
    logging.info("Fuse on table: x %.3f..%.3f  y %.3f..%.3f  yaw %.0f..%.0f deg; grip offset median %.1f mm, max %.1f mm",
                 fx[:, 0].min(), fx[:, 0].max(), fx[:, 1].min(), fx[:, 1].max(),
                 np.degrees(fyaw.min()), np.degrees(fyaw.max()),
                 np.median([abs(r["grip_offset_mm"]) for r in rows]), max(abs(r["grip_offset_mm"]) for r in rows))

    table_x = TABLE_FRONT_X + TABLE_HALF[0]
    case_half = np.abs(rz(case_yaw)) @ np.array([0.096, 0.130])   # bbox of the turned case
    lo = np.minimum(fx.min(0) - 0.04, case_xy - case_half)
    hi = np.maximum(fx.max(0) + 0.04, case_xy + case_half)
    if lo[0] < TABLE_FRONT_X or hi[0] > table_x + TABLE_HALF[0] or lo[1] < -TABLE_HALF[1] or hi[1] > TABLE_HALF[1]:
        logging.warning("Parts reach outside the table top: x %.3f..%.3f  y %.3f..%.3f", lo[0], hi[0], lo[1], hi[1])

    plate = 0.0 if args.plate is None else args.plate
    setup = dict(
        dataset=os.path.relpath(args.dataset, REPO).replace("\\", "/"),
        table_top=top, table_x=table_x, plate_height=plate, grip_shift=args.grip_shift,
        grip_center=bool(args.grip_center),
        case_pos=[float(case_xy[0]), float(case_xy[1]), top + plate + CASE_HALF_Z], case_yaw=case_yaw,
        seat_xy=[float(v) for v in seat_xy], seat_yaw=seat_yaw,
        fuse_default=dict(pos=[float(np.median(fx[:, 0])), float(np.median(fx[:, 1])), top + FUSE_HALF_Z],
                          yaw=float(np.median(fyaw))),
        episodes=rows,
    )
    write_scene(setup)
    p, yaw, tilt = seat_drop(args.collider, setup)

    if args.plate is None:
        # Plate height: the case goes as high as it has to for the fuse, where the hand
        # held it at release, to already be down on the pins.
        seat_above_case = p[2] - setup["case_pos"][2]
        need = np.array([r["fuse_release_z"] for r in rows]) - seat_above_case - CASE_HALF_Z - top
        plate = float(np.median(need))
        logging.info("Plate height from the release heights: median %.1f mm (IQR %.1f..%.1f, min %.1f, max %.1f)",
                     plate * 1000, *(np.percentile(need, [25, 75]) * 1000), need.min() * 1000, need.max() * 1000)
        setup["plate_height"] = plate
        setup["case_pos"][2] = top + plate + CASE_HALF_Z
        write_scene(setup)
        p, yaw, tilt = seat_drop(args.collider, setup)
    else:
        logging.info("Plate height given: %.1f mm", plate * 1000)
    setup["seat_z"] = float(p[2])
    rel = np.array([r["fuse_release_z"] for r in rows]) - setup["seat_z"]
    logging.info("Fuse at release vs seated height: median %+.1f mm, min %+.1f, max %+.1f",
                 np.median(rel) * 1000, rel.min() * 1000, rel.max() * 1000)
    dxy = np.linalg.norm(p[:2] - seat_xy) * 1000
    logging.info("Seated fuse: z %.4f (case top %.4f), xy off %.1f mm, yaw off %.1f deg, tilt %.1f deg",
                 p[2], setup["case_pos"][2] + CASE_HALF_Z, dxy, np.degrees(wrap_half(yaw - seat_yaw)), tilt)
    setup["seat_tilt_deg"] = float(tilt)
    if dxy > 2 or tilt > 5:
        logging.warning("The fuse did not settle onto the pins cleanly -- check the seat position.")

    with open(os.path.join(args.dataset, SETUP_NAME), "w") as f:
        json.dump(setup, f, indent=1)
    with open(os.path.join(args.dataset, "replay_fuse_poses.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    logging.info("Wrote %s and replay_fuse_poses.csv in %s", SETUP_NAME, args.dataset)


# ── run ──────────────────────────────────────────────────────────────────────────────
def replay(sim, setup, ep, dataset, viewer=None, video=None, images=None, settle=0.3, hold=1.0):
    """Replay one episode. images=(renderer, dir): also render every camera in IMAGE_CAMS
    at each logged sample and write dir/<prefix>_{ts}.npy as (N, 480, 640, 3) uint8 BGR,
    row i = sample i -- the same layout as the real imgs_ / front_imgs_ files."""
    m, d = sim.m, sim.d
    q, g, t = load(dataset, ep["ts"])
    outs, next_k = [], 0
    if images is not None:
        for cam, prefix in IMAGE_CAMS:
            path = os.path.join(images[1], f"{prefix}_{ep['ts']}.npy")
            arr = np.lib.format.open_memmap(path + ".tmp", mode="w+", dtype=np.uint8,
                                            shape=(len(t), IMAGE_H, IMAGE_W, 3))
            outs.append((cam, path, arr))

    def grab_images(upto):
        """Render the cameras for every logged sample time already reached."""
        nonlocal next_k
        while next_k < len(t) and upto >= t[next_k]:
            for cam, _, arr in outs:
                images[0].update_scene(d, camera=cam)
                arr[next_k] = images[0].render()[:, :, ::-1]
            next_k += 1
    mujoco.mj_resetData(m, d)
    d.qpos[:] = sim.q_init
    d.ctrl[:] = sim.ctrl_init
    d.qpos[sim.arm_q["left"]] = q[0]
    d.ctrl[sim.arm_act["left"]] = q[0]
    sim.set_grip("left", False)
    fz = ep["fuse_z"]
    set_fuse(d, m, [ep["fuse_x"], ep["fuse_y"], fz], np.radians(ep["fuse_yaw_deg"]))
    mujoco.mj_forward(m, d)
    base0 = d.xpos[sim.base].copy()

    dt = teleop.CONTROL_DT
    frames, next_frame = [], 0.0
    max_lift, track_err = 0.0, 0.0

    wall0 = time.perf_counter()

    def tick():
        nonlocal next_frame
        sim.step(dt)
        if viewer is not None:
            viewer.sync()
            ahead = d.time - (time.perf_counter() - wall0)
            if ahead > 0:
                time.sleep(ahead)
        if video is not None and d.time >= next_frame:
            next_frame += 1 / 30
            video[0].update_scene(d, video[1])
            frames.append(video[0].render()[:, :, ::-1].copy())

    for _ in range(int(settle / dt)):
        tick()
    t0 = d.time
    while d.time - t0 <= t[-1]:
        s = d.time - t0
        k = min(int(np.searchsorted(t, s, side="right")) - 1, len(t) - 2)
        a = np.clip((s - t[k]) / (t[k + 1] - t[k]), 0, 1)
        d.ctrl[sim.arm_act["left"]] = (1 - a) * q[k] + a * q[k + 1]
        sim.set_grip("left", g[k] > GRIP_ON)
        if outs:
            grab_images(s)
        tick()
        max_lift = max(max_lift, d.qpos[fuse_qadr(m)[0] + 2] - fz)
        track_err = max(track_err, float(np.abs(d.qpos[sim.arm_q["left"]] - d.ctrl[sim.arm_act["left"]]).max()))
    if outs:
        grab_images(np.inf)         # any sample the last control step did not reach
        for _, path, arr in outs:
            arr.flush()
            del arr
        while outs:                 # drop every reference to the memmaps before renaming
            _, path, arr = outs.pop()
            del arr
            os.replace(path + ".tmp", path)
    for _ in range(int(hold / dt)):
        tick()

    p, yaw, tilt = fuse_pose(d, m)
    seat = np.array([*setup["seat_xy"], setup["seat_z"]])
    dxy = float(np.linalg.norm(p[:2] - seat[:2]))
    dz = float(p[2] - seat[2])
    dyaw = float(abs(wrap_half(yaw - setup["seat_yaw"])))
    ok = dxy < OK_XY and abs(dz) < OK_Z and dyaw < OK_YAW
    res = dict(ts=ep["ts"], success=int(ok), lifted=int(max_lift > 0.02),
               err_xy_mm=round(dxy * 1000, 2), err_z_mm=round(dz * 1000, 2), err_yaw_deg=round(np.degrees(dyaw), 2),
               tilt_deg=round(tilt, 2), max_lift_mm=round(max_lift * 1000, 1),
               final_x=round(float(p[0]), 4), final_y=round(float(p[1]), 4), final_z=round(float(p[2]), 4),
               arm_track_err_max_deg=round(np.degrees(track_err), 2),
               base_drift_mm=round(float(np.linalg.norm(d.xpos[sim.base][:2] - base0[:2])) * 1000, 2),
               duration_s=round(float(t[-1]), 1))
    return res, frames


def make_sim(collider):
    sim = teleop.Sim(collider=collider)
    sim.q_init = sim.d.qpos.copy()
    sim.ctrl_init = sim.d.ctrl.copy()
    return sim


def read_setup(dataset):
    path = os.path.join(dataset, SETUP_NAME)
    if not os.path.isfile(path):
        raise SystemExit(f"{path} not found -- run `prepare` first")
    with open(path) as f:
        return json.load(f)


def check_scene(sim, setup):
    """The scene xml must hold the table and case that `prepare` computed."""
    m = sim.m
    top = m.body("table").pos[2] + m.geom("table_top").pos[2] + m.geom("table_top").size[2]
    case = m.body("lline_case").pos
    if abs(top - setup["table_top"]) > 1e-4 or np.linalg.norm(case - setup["case_pos"]) > 1e-4:
        raise SystemExit("Scene xml does not match replay_setup.json -- run `prepare` again.")


def run(args):
    setup = read_setup(args.dataset)
    eps = {e["ts"]: e for e in setup["episodes"]}
    if args.episode:
        todo = [e for e in args.episode.split(",")]
    elif args.episodes_file:
        with open(args.episodes_file, encoding="utf-8") as f:
            todo = [ln.strip() for ln in f if ln.strip() and not ln.startswith("#")]
    elif args.all:
        todo = list(eps)
    else:
        raise SystemExit("Give --episode TS[,TS...], --episodes-file or --all")
    missing = [ts for ts in todo if ts not in eps]
    if missing:
        raise SystemExit(f"Unknown episode(s): {missing}")

    if args.jobs > 1 and len(todo) > 1 and not args.viewer and not args.video:
        return run_parallel(args, todo)

    sim = make_sim(args.collider)
    check_scene(sim, setup)
    viewer = video = None
    if args.viewer:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(sim.m, sim.d)
        viewer.cam.lookat[:] = [0.42, 0.1, 0.8]
        viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.4, 200.0, -25.0
    if args.video:
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [0.42, 0.1, 0.80]
        cam.distance, cam.azimuth, cam.elevation = 1.2, 200.0, -28.0
        video = (mujoco.Renderer(sim.m, 480, 720), cam)
    image_r = None
    if args.images:
        os.makedirs(args.images, exist_ok=True)
        image_r = mujoco.Renderer(sim.m, IMAGE_H, IMAGE_W)

    results = []
    for i, ts in enumerate(todo):
        t0 = time.perf_counter()
        images = (image_r, args.images) if image_r else None
        res, frames = replay(sim, setup, eps[ts], args.dataset, viewer, video, images)
        results.append(res)
        logging.info("[%d/%d] %s  %s  xy %.1f mm  z %+.1f mm  yaw %.1f deg  lift %.0f mm  (%.0f s)",
                     i + 1, len(todo), ts, "OK  " if res["success"] else "FAIL", res["err_xy_mm"], res["err_z_mm"],
                     res["err_yaw_deg"], res["max_lift_mm"], time.perf_counter() - t0)
        if args.video and frames:
            import cv2
            out = args.video if len(todo) == 1 else args.video.replace(".mp4", f"_{ts}.mp4")
            vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), 30, (frames[0].shape[1], frames[0].shape[0]))
            for fr in frames:
                vw.write(fr)
            vw.release()
            logging.info("Video: %s", out)
    write_results(args.out, results)
    if viewer is not None:
        viewer.close()


def write_results(path, results):
    if not path or not results:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0]))
        w.writeheader()
        w.writerows(results)
    n = len(results)
    ok = sum(r["success"] for r in results)
    lifted = sum(r["lifted"] for r in results)
    logging.info("Results: %d/%d assembled, %d/%d lifted -> %s", ok, n, lifted, n, path)


def run_parallel(args, todo):
    """Split the episodes over child processes (each bakes its own colliders once)."""
    # On Windows the children have to go through the same launcher (symlink fix).
    entry = os.environ.get("RBY1_REPLAY_ENTRY", os.path.abspath(__file__))
    chunks = [todo[i::args.jobs] for i in range(args.jobs) if todo[i::args.jobs]]
    parts, procs = [], []
    for k, chunk in enumerate(chunks):
        part = f"{args.out}.part{k}"
        parts.append(part)
        cmd = [sys.executable, entry, "--dataset", args.dataset, "run", "--episode", ",".join(chunk),
               "--collider", args.collider, "--jobs", "1", "--out", part]
        if args.images:
            cmd += ["--images", args.images]
        procs.append(subprocess.Popen(cmd))
    logging.info("Running %d episodes in %d processes ...", len(todo), len(procs))
    codes = [p.wait() for p in procs]
    results = []
    for part in parts:
        if os.path.isfile(part):
            with open(part) as f:
                for r in csv.DictReader(f):
                    results.append({k: (float(v) if k != "ts" else v) for k, v in r.items()})
            os.remove(part)
    for r in results:
        for k in ("success", "lifted"):
            r[k] = int(r[k])
    results.sort(key=lambda r: r["ts"])
    write_results(args.out, results)
    if any(codes):
        raise SystemExit(f"{sum(1 for c in codes if c)} worker(s) failed")


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s")
    ap = argparse.ArgumentParser(description="Replay KIMM episodes in MuJoCo")
    ap.add_argument("--dataset", default=DEFAULT_DATASET)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("prepare", help="Derive table / case / per-episode fuse poses and write the scene")
    p.add_argument("--collider", choices=("coacd", "sdf", "convex"), default="sdf")
    p.add_argument("--plate", type=float, default=PLATE_HEIGHT,
                   help=f"Fixture plate height under the case in m (default {PLATE_HEIGHT})")
    p.add_argument("--plate-auto", dest="plate", action="store_const", const=None,
                   help="Compute the plate height from the release heights instead")
    p.add_argument("--grip-shift", type=float, default=GRIP_SHIFT,
                   help="Place each fuse so the fingers grip it this far (m) further from the stud than the "
                        f"release implies (default {GRIP_SHIFT})")
    p.add_argument("--case-xy", type=float, nargs=2, default=CASE_XY, metavar=("X", "Y"),
                   help=f"Case centre in m (default {CASE_XY[0]} {CASE_XY[1]})")
    p.add_argument("--case-yaw", type=float, default=CASE_YAW_DEG, help=f"Case yaw in deg (default {CASE_YAW_DEG})")
    p.add_argument("--case-auto", action="store_true",
                   help="Place the case from the release poses instead (fuse seat under the mean release point)")
    p.add_argument("--grip-center", action="store_true",
                   help="Grip every fuse at its centre (then --grip-shift away from the stud) instead of "
                        "where the release implies")
    r = sub.add_parser("run", help="Replay episodes")
    r.add_argument("--episode", help="TS or TS,TS,...")
    r.add_argument("--all", action="store_true")
    r.add_argument("--collider", choices=("coacd", "sdf", "convex"), default="sdf")
    r.add_argument("--viewer", action="store_true", help="Watch it (slow, one episode at a time)")
    r.add_argument("--video", help="Write an mp4 per episode")
    r.add_argument("--episodes-file", help="Episode list, one TS per line (# comments), e.g. replay_success_episodes.txt")
    r.add_argument("--images", metavar="DIR",
                   help="Also save the camera views like the real data: DIR/imgs_{ts}.npy (left-gripper D405) and "
                        "DIR/front_imgs_{ts}.npy (head D455), each (N, 480, 640, 3) uint8 BGR, one row per logged "
                        "sample (about 2.2 GB per episode for both)")
    r.add_argument("--jobs", type=int, default=1, help="Parallel processes for --all")
    r.add_argument("--out", default=None, help="Results csv (default: <dataset>/replay_results.csv)")
    args = ap.parse_args()
    args.dataset = os.path.abspath(args.dataset)
    if args.cmd == "run" and args.images:
        args.images = os.path.abspath(args.images)
    if args.cmd == "run" and args.out is None:
        args.out = os.path.join(args.dataset, "replay_results.csv")
    (prepare if args.cmd == "prepare" else run)(args)
