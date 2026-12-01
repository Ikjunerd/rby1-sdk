# Dataset Video
# Renders a recorded episode as an mp4 with the motion that was logged alongside each
# frame burned into it, so a dataset can be checked by watching it.
#
# What this is for: the numbers and the pictures are stored in separate files and nothing
# in the format proves they line up. Playing them back together is how a mismatch shows
# itself -- a gripper value that flips a second after the fingers visibly close, or a
# pose that moves while the picture does not.
#
# Each frame is the camera picture with the logged values burned in, then the overview
# (front) camera's picture when the episode has a front_imgs_*.npy, and beside them a
# plot panel: hand position (cm, relative to the first sample), hand rotation as
# roll / pitch / yaw (deg, from the quaternion), the gripper and, when the episode has a
# joints_*.npy, each arm joint's torque (Nm), with a cursor at the current frame.
#
# One video per arm. The two arms are not rendered side by side because they do not have
# the same number of frames: each arm samples at its own camera's rate, so their indices
# do not correspond.
#
# Usage:
#     python 93_dataset_video.py                              # latest episode, left arm
#     python 93_dataset_video.py --arm both                   # both arms
#     python 93_dataset_video.py --dataset ~/dataset --arm right
#     python 93_dataset_video.py --episode 20260820_112712
#     python 93_dataset_video.py --out /tmp                   # where to write

import argparse
import glob
import os

import numpy as np

try:
    import imageio_ffmpeg  # bundled ffmpeg with libx264 -- OpenCV here has no H.264 encoder
except ImportError:
    imageio_ffmpeg = None

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

try:
    import cv2
except ImportError:
    cv2 = None

ARM_DIR = {"right": "rby-right-arm", "left": "rby-left-arm"}

FONT = cv2.FONT_HERSHEY_SIMPLEX if cv2 else None
FG = (255, 255, 255)
DIM = (170, 170, 170)
BAR_BG = (60, 60, 60)
BAR_FG = (80, 220, 80)


def episodes(arm_dir):
    """Episode timestamps present in a directory, oldest first."""
    return sorted(os.path.basename(p)[len("motions_"):-len(".npy")]
                  for p in glob.glob(os.path.join(arm_dir, "motions_*.npy")))


def load_episode(arm_dir, ts):
    imgs_path = os.path.join(arm_dir, f"imgs_{ts}.npy")
    if not os.path.exists(imgs_path):
        return None, None, None, None, None
    # mmap: an episode can be gigabytes, and only one frame is needed at a time.
    imgs = np.load(imgs_path, mmap_mode="r")
    motions = np.load(os.path.join(arm_dir, f"motions_{ts}.npy"))

    times_path = os.path.join(arm_dir, f"times_{ts}.csv")
    sample_wall = None
    if os.path.exists(times_path):
        rows = np.genfromtxt(times_path, delimiter=",", names=True)
        sample_wall = np.atleast_1d(rows["sample_wall"])

    # [q, qd, tau] per row (7 each); a few early episodes have [qd, tau], older ones none.
    joints_path = os.path.join(arm_dir, f"joints_{ts}.npy")
    joints = np.load(joints_path) if os.path.exists(joints_path) else None

    front_path = os.path.join(arm_dir, f"front_imgs_{ts}.npy")
    front = np.load(front_path, mmap_mode="r") if os.path.exists(front_path) else None
    return imgs, motions, sample_wall, joints, front


def playback_fps(sample_wall, fallback):
    """Real-time playback rate, taken from the recorded sample times when available.

    The mean gap, but over normal gaps only: a pause while the operator repositions would
    drag a plain mean down and play the whole episode back in slow motion. Not the median
    either -- at 30 Hz most gaps are one ~30 ms collector tick and every so often one is
    two, so the median alone runs the video ~10% fast.
    """
    if sample_wall is None or len(sample_wall) < 2:
        return fallback
    d = np.diff(sample_wall)
    d = d[d < 3 * np.median(d)]
    dt = d.mean() if len(d) else 0.0
    return float(np.clip(1.0 / dt, 1.0, 120.0)) if dt > 0 else fallback


def draw_overlay(frame, i, total, motion, elapsed):
    h, w = frame.shape[:2]
    pad, line = 8, 18
    box_h = line * 4 + pad
    # Darken behind the text rather than drawing on the picture: the scene is whatever the
    # gripper is looking at, and white text on a pale object is unreadable.
    strip = frame[h - box_h:h, 0:w]
    frame[h - box_h:h, 0:w] = (strip * 0.35).astype(np.uint8)

    x, y, z, qx, qy, qz, qw, grip = motion
    y0 = h - box_h + line
    cv2.putText(frame, f"frame {i+1}/{total}   t {elapsed:6.2f}s", (pad, y0), FONT, 0.45, DIM, 1)
    cv2.putText(frame, f"xyz  {x:+.4f} {y:+.4f} {z:+.4f}", (pad, y0 + line), FONT, 0.45, FG, 1)
    cv2.putText(frame, f"quat {qx:+.3f} {qy:+.3f} {qz:+.3f} {qw:+.3f}", (pad, y0 + 2 * line), FONT, 0.45, FG, 1)

    gy = y0 + 3 * line
    if np.isnan(grip):
        cv2.putText(frame, "grip  n/a (no gripper bus)", (pad, gy), FONT, 0.45, DIM, 1)
    else:
        cv2.putText(frame, f"grip  {grip:.2f}", (pad, gy), FONT, 0.45, FG, 1)
        bx, bw, bh = pad + 110, 120, 10
        cv2.rectangle(frame, (bx, gy - bh), (bx + bw, gy), BAR_BG, -1)
        cv2.rectangle(frame, (bx, gy - bh), (bx + int(bw * float(np.clip(grip, 0, 1))), gy), BAR_FG, -1)
        cv2.putText(frame, "open" if grip < 0.5 else "closed", (bx + bw + 8, gy), FONT, 0.4, DIM, 1)
    return frame


def quat_to_rpy_deg(q):
    """(N, 4) quaternions [qx, qy, qz, qw] -> (N, 3) roll, pitch, yaw in degrees, unwrapped."""
    qx, qy, qz, qw = q.T
    roll = np.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1, 1))
    yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return np.rad2deg(np.unwrap(np.stack([roll, pitch, yaw], 1), axis=0))


def make_plot_panel(t, motions, w, h, torque=None):
    """Draw the whole episode's curves once. Returns (BGR image, time -> pixel x).

    Rendering a matplotlib figure per frame would take minutes for a long episode; the
    curves never change, so only the cursor is drawn per frame.
    """
    pos = (motions[:, :3] - motions[0, :3]) * 100.0
    rpy = quat_to_rpy_deg(motions[:, 3:7])
    grip = motions[:, 7]

    dpi = 100
    ratios = [1.2, 1.2, 0.7] + ([1.4] if torque is not None else [])
    fig, axes = plt.subplots(len(ratios), 1, figsize=(w / dpi, h / dpi), dpi=dpi, sharex=True,
                             gridspec_kw={"height_ratios": ratios})
    for k, (n, c) in enumerate(zip("xyz", ("tab:red", "tab:green", "tab:blue"))):
        axes[0].plot(t, pos[:, k], color=c, lw=1.2, label=n)
    axes[0].set_ylabel("pos Δ [cm]", fontsize=8)
    for k, (n, c) in enumerate(zip(("roll", "pitch", "yaw"), ("tab:red", "tab:green", "tab:blue"))):
        axes[1].plot(t, rpy[:, k], color=c, lw=1.2, label=n)
    axes[1].set_ylabel("rot [deg]", fontsize=8)
    axes[2].plot(t, grip, color="k", lw=1.2)
    axes[2].set_ylim(-0.1, 1.1)
    axes[2].set_yticks([0, 1], ["open", "closed"])
    axes[2].set_ylabel("gripper", fontsize=8)
    if torque is not None:
        cmap = plt.get_cmap("tab10")
        for k in range(torque.shape[1]):
            axes[3].plot(t, torque[:, k], color=cmap(k), lw=1.0, label=f"j{k}")
        axes[3].set_ylabel("torque [Nm]", fontsize=8)
    axes[-1].set_xlabel("t [s]", fontsize=8)
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.tick_params(labelsize=7)
        if torque is not None and ax is axes[3]:
            ax.legend(fontsize=6, ncol=torque.shape[1], loc="upper left", handlelength=1.0, columnspacing=0.8)
        elif ax is not axes[2]:
            ax.legend(fontsize=7, ncol=3, loc="upper left")
            lo, hi = ax.get_ylim()
            if hi - lo < 1.0:  # a still arm: keep the flat lines readable, not zoomed noise
                mid = (lo + hi) / 2
                ax.set_ylim(mid - 0.5, mid + 0.5)
    fig.tight_layout()
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[..., :3][..., ::-1].copy()
    fig_h = img.shape[0]
    to_px = axes[0].transData
    x0 = to_px.transform((t[0], 0))[0]
    x1 = to_px.transform((t[-1], 0))[0] if t[-1] > t[0] else x0 + 1
    y_top = fig_h - axes[0].get_window_extent().y1
    y_bot = fig_h - axes[-1].get_window_extent().y0
    plt.close(fig)

    def cursor_x(ti):
        return int(round(x0 + (ti - t[0]) / max(t[-1] - t[0], 1e-9) * (x1 - x0)))

    return img, cursor_x, (int(y_top), int(y_bot))


def render(arm, arm_dir, ts, out_dir, fallback_fps):
    imgs, motions, sample_wall, joints, front = load_episode(arm_dir, ts)
    if imgs is None:
        print(f"  {arm}: episode {ts} has no imgs_*.npy (poses only) -- skipped")
        return None
    n = min(len(imgs), len(motions))
    if n == 0:
        print(f"  {arm}: episode {ts} is empty -- skipped")
        return None
    if len(imgs) != len(motions):
        # Should not happen: the collector drops a sample rather than let these diverge.
        print(f"  {arm}: WARNING imgs {len(imgs)} != motions {len(motions)}, rendering {n}")

    fps = playback_fps(sample_wall, fallback_fps)
    h, w = imgs.shape[1:3]
    # No front file, or one that does not line up -> just leave the view out.
    if front is not None and len(front) < n:
        front = None
    front_w = 0
    if front is not None:
        fh, fw = front.shape[1:3]
        front_w = int(round(fw * h / fh))
    t0 = sample_wall[0] if sample_wall is not None and len(sample_wall) else 0.0
    if sample_wall is not None and len(sample_wall) >= n:
        t = sample_wall[:n] - t0
    else:
        t = np.arange(n) / fps

    # No joints file (older episodes) -> no torque plot, the panel is as before.
    # Torque is the last block either way: 3 blocks (q, qd, tau) or 2 (qd, tau).
    torque = None
    if joints is not None and len(joints) >= n:
        cols = joints.shape[1]
        torque = joints[:n, cols - cols // (3 if cols % 3 == 0 else 2):]
    panel, cursor_x, (y_top, y_bot) = (make_plot_panel(t, motions[:n], w, h, torque) if plt is not None
                                       else (None, None, (0, 0)))
    out_w = w + front_w + (panel.shape[1] if panel is not None else 0)

    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"{ARM_DIR[arm]}_{ts}.mp4")
    # H.264 through imageio-ffmpeg plays in browsers and any player. OpenCV's own mp4v is
    # the fallback: it needs no extra package but many players will not open it.
    if imageio_ffmpeg is not None:
        codec = "h264"
        gen = imageio_ffmpeg.write_frames(out_path, (out_w, h), fps=fps, codec="libx264",
                                          pix_fmt_in="bgr24", pix_fmt_out="yuv420p",
                                          quality=7, macro_block_size=1)
        gen.send(None)
        write = gen.send
    else:
        codec = "mp4v"
        writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (out_w, h))
        if not writer.isOpened():
            print(f"  {arm}: could not open a writer for {out_path}")
            return None
        write = writer.write

    for i in range(n):
        frame = draw_overlay(np.array(imgs[i]), i, n, motions[i], t[i])  # mmap -> writable copy
        if front is not None:
            f = np.array(front[i])
            if f.shape[0] != h:
                f = cv2.resize(f, (front_w, h))
            cv2.putText(f, "front", (8, 20), FONT, 0.5, FG, 1)
            frame = np.hstack([frame, f])
        if panel is not None:
            side = panel.copy()
            cx = cursor_x(t[i])
            cv2.line(side, (cx, y_top), (cx, y_bot), (0, 0, 255), 1)
            frame = np.hstack([frame, side[:h]])
        write(np.ascontiguousarray(frame))
    if codec == "h264":
        gen.close()
    else:
        writer.release()
    print(f"  {arm}: {n} frames, {out_w}x{h} @ {fps:.1f} fps ({codec}) -> {out_path}")
    return out_path


def main():
    ap = argparse.ArgumentParser(description="93_dataset_video")
    ap.add_argument("--dataset", type=str, default=os.path.expanduser("~/dataset"))
    ap.add_argument("--arm", choices=("right", "left", "both"), default="left")
    ap.add_argument("--episode", type=str, default=None, help="Episode timestamp (default: the latest)")
    ap.add_argument("--all", action="store_true", help="Render every episode, not just one")
    ap.add_argument("--out", type=str, default=None, help="Output directory (default: alongside the data)")
    ap.add_argument("--fps", type=float, default=15.0, help="Playback fps when the episode has no times_*.csv")
    args = ap.parse_args()

    if cv2 is None:
        print("opencv is required: pip3 install opencv-python")
        return

    arms = ("right", "left") if args.arm == "both" else (args.arm,)
    for arm in arms:
        arm_dir = os.path.join(args.dataset, ARM_DIR[arm])
        if not os.path.isdir(arm_dir):
            print(f"{arm}: {arm_dir} does not exist -- skipped")
            continue
        eps = episodes(arm_dir)
        if not eps:
            print(f"{arm}: no episodes in {arm_dir}")
            continue
        if args.episode:
            if args.episode not in eps:
                print(f"{arm}: episode {args.episode} not found. Available: {', '.join(eps)}")
                continue
            chosen = [args.episode]
        else:
            chosen = eps if args.all else [eps[-1]]

        print(f"{arm}: {len(eps)} episode(s) in {arm_dir}")
        for ts in chosen:
            render(arm, arm_dir, ts, args.out or arm_dir, args.fps)


if __name__ == "__main__":
    main()
