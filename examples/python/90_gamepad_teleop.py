################### CAUTION ###################
# CAUTION:
# Ensure that the robot has enough surrounding clearance before running this example.
###############################################

# Gamepad Teleoperation (Cartesian jog, either arm or both)
# Jogs the selected arm one fixed step per stick push. Each step is issued as a single
# Cartesian command seeded from the measured pose, so the arm moves only while a step is
# running and stops where it lands. With both arms selected the same step goes to both in
# one command, so they set off together.
#
# The pad mapping and its edge detection live in 00_helper_joystick; the robot motion and
# the grippers live in 00_helper. What is left here is the loop that joins them.
#
# Those two helpers are resolved from this file's own directory, not the working one, so
# the three files run from anywhere as long as they sit together. Copying them into a
# folder of their own is the tidiest way to carry the teleop to another machine -- it
# leaves that machine's SDK examples, 00_helper.py included, untouched.
#
# Usage example:
#     python 90_gamepad_teleop.py                  # defaults: localhost:50051, model a
#     python 90_gamepad_teleop.py --address 192.168.30.1:50051 --model a
#     python 90_gamepad_teleop.py --probe          # print axis/button indices only
#     python 90_gamepad_teleop.py --gripper        # also drive the grippers (real robot only)
#     python 90_gamepad_teleop.py --fake-gripper   # log the toggles; nothing moves (sim)
#     python 90_gamepad_teleop.py --collect --camera-right 409122271622
#     python 90_gamepad_teleop.py --collect --fake-camera   # sim: synthetic frames
#
# Controls (defaults; verify with --probe):
#   Left stick     : one 1 cm step in x / y per push (re-centre to step again)
#   D-pad up/down  : one 1 cm step in z per press
#   X (held)       : 2 mm steps instead of 1 cm (fine positioning)
#   Right stick X  : one wrist-yaw step per push
#   L button       : control the LEFT arm
#   R button       : control the RIGHT arm
#   L + R together : control BOTH arms (hold one down, press the other)
#   R stick click  : print both arms' joint angles and end effector poses
#   RT             : toggle the selected arm's gripper open<->closed (both if both selected)
#                    (--gripper on real hardware, --fake-gripper to log only)
#   Start          : begin recording; press again to end the episode and save
#   Back           : stop recording, discard, return to the ready pose
#   B              : discard what has been recorded so far
#   A              : lift the selected hand 3 cm, carry it to _REPOSITION_ANCHOR +-3 cm in x/y,
#                    set it back down (orientation held). Recording is left as it is.
#   Ctrl+C         : stop

import argparse
import importlib
import logging
import os
import signal
import sys
import time

import numpy as np

# Resolve the helpers no matter which directory the script is launched from.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

helper = importlib.import_module("00_helper")
joystick = importlib.import_module("00_helper_joystick")
collect = importlib.import_module("00_helper_collect")

logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s")

_DEFAULT_ADDRESS = "localhost:50051"

_DT = 0.05          # 20 Hz stream
_STEP_SIZE = 0.01         # metres per push (default)
_FINE_STEP_SIZE = 0.002   # metres per push while X is held
_YAW_STEP = 0.10    # rad per push

# Each episode reset puts the left wrist's last joint (left_arm_6, the one the right stick
# turns) at 0 deg plus uniform noise in +-this, so episodes do not all start at one yaw.
_RESET_WRIST_NOISE_DEG = 10.0

# Each episode reset first raises both hands this far (m) straight up, then moves to the
# ready pose, so the return trip clears the fixtures around the work area.
_RESET_LIFT = 0.05

# After reaching the ready pose the left hand is slid to a random point within this
# radius (m) in x/y, z and orientation held, so episodes do not all start at one spot.
# Uniform over the disc. Moves at _REPOSITION_SPEED.
_RESET_XY_RADIUS = 0.05
_RESET_XY_SIDES = ("left",)
# ...and lowered by this much (m) in the same move: the start height sits this far
# below the plain ready pose's. Only z; orientation is the ready pose's.
_RESET_DZ = -0.03

# A: how far the hand is lifted before being shifted, and the x/y noise range (m).
_REPOSITION_LIFT = 0.03
_REPOSITION_NOISE = 0.03
# Speed of the A moves relative to the default Cartesian limits (1.0 = 0.3 m/s, 1.5 s
# minimum per move). 0.5: half the velocity/acceleration, 3 s minimum per move.
_REPOSITION_SPEED = 0.5
# Where A sets the hand down: this pose with x/y jittered by +-_REPOSITION_NOISE, z and
# orientation exact. Base frame, xyz (m) + quat (x, y, z, w). Set by hand on the real
# robot 2026-12-01 (left hand over the work area). A side not listed jitters around
# wherever its hand is at the time.
_REPOSITION_ANCHOR = {
    "left": ((0.3578, 0.0675, 0.9865), (-0.0001, 0.0, 0.0199, 0.9998)),
}


def noisy_left_ready():
    """Left ready pose with left_arm_6 at 0 deg plus uniform +-_RESET_WRIST_NOISE_DEG."""
    left = helper.READY_LEFT_ARM.copy()
    noise = np.random.uniform(-_RESET_WRIST_NOISE_DEG, _RESET_WRIST_NOISE_DEG)
    left[6] = np.deg2rad(noise)
    logging.info("Ready: left_arm_6 = %+.1f deg (0 +- %.0f noise)", noise, _RESET_WRIST_NOISE_DEG)
    return left


def main(address, model, power, servo, gripper_mode, collect_args, gripper_host=None):
    pad = joystick.Gamepad()
    if gripper_mode == "remote":
        gripper = helper.open_remote_grippers(gripper_host)
    elif gripper_mode:
        gripper = helper.open_grippers(fake=gripper_mode == "fake")
    else:
        gripper = None

    robot = helper.initialize_robot(address, model, power, servo)
    robot.set_parameter("cartesian_command.cutoff_frequency", "5")
    robot_model = robot.model()
    # Collecting: the first episode starts from a randomised wrist too, like every reset.
    helper.move_to_ready(robot, robot_model, left_arm=noisy_left_ready() if collect_args is not None else None)
    if collect_args is not None and gripper is not None:
        gripper.open_full()  # every episode starts with the hands wide open

    jogger = helper.ArmJogger(robot, robot_model)

    def ready_xy_noise():
        """Slide the recorded hand off the ready spot. Stream must already be cancelled."""
        if not jogger.shift_xy(_RESET_XY_SIDES, _RESET_XY_RADIUS, _RESET_DZ, speed=_REPOSITION_SPEED):
            logging.error("Ready xy noise refused -- starting from the plain ready spot.")

    # Collecting: the first episode starts from a randomised spot too, like every reset.
    # The jog box was centred on the plain ready pose above, so the noise cannot creep it.
    if collect_args is not None:
        jogger.cancel()
        ready_xy_noise()
        jogger.reopen()

    cameras, collector, recording = {}, None, False
    if collect_args is not None:
        cameras = collect.open_cameras(
            collect_args["serials"], fake=collect_args["fake"],
            width=collect_args["width"], height=collect_args["height"], fps=collect_args["fps"],
            source=collect_args.get("source", "direct"),
        )
        collector = collect.ArmCollector(robot, robot_model, cameras, gripper, collect_args["dataset"],
                                         sides=collect_args.get("sides", collect.SIDES))
        logging.info("Recording armed. Start = begin/end episode, Back = discard, B = clear, A = reposition.")

    running = [True]

    def _stop(signum, frame):
        logging.info("Ctrl+C — stopping.")
        running[0] = False

    signal.signal(signal.SIGINT, _stop)

    def return_to_ready():
        """Reset between episodes. The jog stream has to let go first.

        movej is a one-shot command and the stream holds the arms with a long
        control_hold_time, so a reset issued while the stream is open is simply refused.
        Hand control back, move, then take it again.
        """
        jogger.cancel()
        # Up first, then over: going straight to the ready pose swept the hand through the
        # fixtures around the work area.
        logging.info("Reset: lifting both hands %.0f cm", _RESET_LIFT * 100)
        if not jogger.lift(_RESET_LIFT):
            logging.error("Lift refused -- not moving to the ready pose; the arms stay where they are.")
            jogger.reopen()
            return
        # Release only once clear of the work area: opening down there knocked into things.
        if gripper is not None:
            gripper.open_full()
        if not helper.move_to_ready(robot, robot_model, fatal=False, left_arm=noisy_left_ready()):
            logging.error("Ready pose refused -- the arms are where you left them.")
        else:
            ready_xy_noise()
        jogger.reopen()

    logging.info(
        "Teleop active, controlling %s. %.0f mm per push (%.0f mm with X held). L / R to switch, L+R for both. Ctrl+C to stop.",
        joystick.selection_name(pad.selected),
        _STEP_SIZE * 1000,
        _FINE_STEP_SIZE * 1000,
    )

    while running[0]:
        pad_input = pad.poll()

        if pad_input.selection_changed:
            logging.info("Controlling %s.", joystick.selection_name(pad_input.selected))

        if pad_input.capture:
            jogger.log_poses()

        if pad_input.reposition:
            # One-shot moves, so the jog stream has to let go first, as in a reset.
            jogger.cancel()
            anchors = {s: helper.pose_to_mat(*p) for s, p in _REPOSITION_ANCHOR.items()}
            if not jogger.reposition(pad_input.selected, _REPOSITION_LIFT, _REPOSITION_NOISE, anchors,
                                     speed=_REPOSITION_SPEED):
                logging.error("Reposition refused -- the hand stopped where it got to.")
            jogger.reopen()

        # Episode control, same meaning as omy_collect_pick.py: the first Start opens an
        # episode and the second closes and writes it.
        if collector is not None:
            if pad_input.start:
                if not recording:
                    collector.start()
                    # Bold red, so it stands out in the scrolling log.
                    logging.info("\033[1;31m● RECORDING STARTED\033[0m")
                    recording = True
                else:
                    collector.stop()
                    collector.save()
                    logging.info("\033[1;32m● EPISODE %d SAVED\033[0m", collector.episode_count)
                    recording = False
                    return_to_ready()
            if pad_input.back:
                if recording:
                    collector.stop()
                    recording = False
                collector.clear()
                return_to_ready()
            if pad_input.clear:
                if recording:
                    collector.stop()
                    recording = False
                collector.clear()

        for side in pad_input.grip_toggle:
            if gripper is not None:
                gripper.toggle(side)

        # Nothing pushed: send nothing. Re-sending the target every cycle restarts the
        # trajectory generator and cripples the step, and polling the stream with
        # request_feedback() instead was observed to wedge it (the call blocks inside gRPC
        # holding the GIL, so even Ctrl+C stops working). control_hold_time keeps both arms
        # held meanwhile, and a fault surfaces on the next step.
        if not pad_input.idle:
            step = _FINE_STEP_SIZE if pad_input.x_held else _STEP_SIZE
            delta = None if pad_input.direction is None else pad_input.direction * step
            yaw = None if pad_input.yaw is None else pad_input.yaw * _YAW_STEP
            if not jogger.step(pad_input.selected, delta, yaw):
                break

        time.sleep(_DT)

    if collector is not None and recording:
        collector.stop()
    # dict(...) by identity: one camera can be shared by both sides, and stopping a
    # pipeline twice raises.
    for cam in {id(c): c for c in cameras.values()}.values():
        cam.stop()
    jogger.cancel()
    if gripper is not None:
        gripper.stop()
    pad.close()
    logging.info("Done.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="90_gamepad_teleop")
    parser.add_argument(
        "--address", type=str, default=_DEFAULT_ADDRESS, help=f"Robot address (default: '{_DEFAULT_ADDRESS}')"
    )
    parser.add_argument("--model", type=str, default="a", help="Robot Model Name (default: 'a')")
    parser.add_argument("--power", type=str, default=".*", help="Power device name regex")
    parser.add_argument("--servo", type=str, default=".*", help="Servo name regex")
    parser.add_argument("--probe", action="store_true", help="Print axis/button indices and exit")
    parser.add_argument(
        "--gripper",
        action="store_true",
        help="Drive the grippers from RT. Real robot only, and homes both hands at startup.",
    )
    parser.add_argument(
        "--fake-gripper",
        action="store_true",
        help="Log RT gripper toggles without touching any bus. For the simulator, which has none.",
    )
    parser.add_argument("--collect", action="store_true", help="Record episodes to --dataset")
    parser.add_argument("--dataset", type=str, default="dataset", help="Dataset root (default: ./dataset)")
    parser.add_argument("--camera-right", type=str, default=None, help="Serial of the right gripper's D405")
    parser.add_argument("--camera-left", type=str, default=None, help="Serial of the left gripper's D405")
    parser.add_argument("--camera-front", type=str, default=None, help="Serial of the overview D455 (optional)")
    parser.add_argument("--fake-camera", action="store_true", help="Synthetic frames instead of a D405")
    parser.add_argument("--cam-width", type=int, default=collect.CAM_WIDTH)
    parser.add_argument("--cam-height", type=int, default=collect.CAM_HEIGHT)
    parser.add_argument("--cam-fps", type=int, default=collect.CAM_FPS)
    args = parser.parse_args()

    if args.probe:
        joystick.probe(joystick.open_pad())
    else:
        mode = "fake" if args.fake_gripper else ("real" if args.gripper else None)
        collect_args = None
        if args.collect:
            # Only sides that were given a camera get one. With a single camera on the
            # bench, name the arm it is mounted on; the other arm still records poses.
            serials = {}
            if args.fake_camera:
                serials = {"right": None, "left": None}
            else:
                if args.camera_right is not None:
                    serials["right"] = args.camera_right or None
                if args.camera_left is not None:
                    serials["left"] = args.camera_left or None
            if args.camera_front is not None:
                serials[collect.FRONT] = None if args.fake_camera else (args.camera_front or None)
            collect_args = {
                "serials": serials, "fake": args.fake_camera, "dataset": args.dataset,
                "width": args.cam_width, "height": args.cam_height, "fps": args.cam_fps,
            }
        main(args.address, args.model, args.power, args.servo, mode, collect_args)
