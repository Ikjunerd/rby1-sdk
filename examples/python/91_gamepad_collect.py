################### CAUTION ###################
# CAUTION:
# Ensure that the robot has enough surrounding clearance before running this example.
###############################################

# Gamepad Teleoperation with Data Collection
# The same teleop as 90_gamepad_teleop.py, with recording and the grippers already
# switched on and the real robot's address, dataset path and camera serials filled in.
# Nothing here that 90_ cannot do from the command line -- this is that command line,
# kept in a file so an episode starts with one word.
#
# Everything stays overridable, so the same script serves the simulator:
#     python 91_gamepad_collect.py                              # real robot, as configured
#     python 91_gamepad_collect.py --address localhost:50051 --fake-camera --no-gripper
#
# Controls: as 90_gamepad_teleop.py. Recording is on Start -- press once to open an
# episode, again to close it and write both arms to --dataset.

import argparse
import importlib
import logging
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

collect = importlib.import_module("00_helper_collect")
teleop = importlib.import_module("90_gamepad_teleop")

logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s")

# ── Site configuration ────────────────────────────────────────────────────────────────
# Measured on the real robot 2026-12-01. Override with --address to drive the simulator.
ADDRESS = "192.168.30.1:50051"   # reached through 10.10.10.2 (UPC) on enp7s0
MODEL = "m"                      # 26 DOF; "a" / "ub" fail with "joint state size does not match DOF"

DATASET = os.path.expanduser("~/dataset")

# Gripper camera serials (librealsense ones), same as rby1kit configs/base.yaml:
# right_wrist / left_wrist. Set a side to NO_CAMERA when no camera is mounted on it.
NO_CAMERA = "none"
CAMERA_RIGHT = "409122273407"
CAMERA_LEFT = "230422271529"
# Overview camera in front of the robot (D455F), rby1kit configs/base.yaml: front.
# Its frames are stored in every recorded arm's dataset. NO_CAMERA to skip it.
CAMERA_FRONT = "338122303338"

# Arms that get a dataset. Only the left arm is recorded (no right-arm images or poses);
# the right arm can still be jogged. Override with --sides right left.
RECORD_SIDES = ("left",)

# rby1kit-camera-server owns the RealSense devices on this PC, so frames are read from
# its shared memory ("server", colour only). Use "direct" only with that server stopped.
CAMERA_SOURCE = "server"

# The grippers' Dynamixel bus is on the UPC, run by rby1kit-gripper-server. Note it
# serves one client at a time: stop rby1kit-teleop before starting this.
GRIPPER_HOST = "10.10.10.2"


def main():
    parser = argparse.ArgumentParser(description="91_gamepad_collect")
    parser.add_argument("--address", type=str, default=ADDRESS, help=f"Robot address (default: '{ADDRESS}')")
    parser.add_argument("--model", type=str, default=MODEL, help=f"Robot model (default: '{MODEL}')")
    parser.add_argument("--power", type=str, default=".*", help="Power device name regex")
    parser.add_argument("--servo", type=str, default=".*", help="Servo name regex")
    parser.add_argument("--dataset", type=str, default=DATASET, help=f"Dataset root (default: '{DATASET}')")
    parser.add_argument("--camera-right", type=str, default=CAMERA_RIGHT,
                        help=f"Right gripper camera serial, or '{NO_CAMERA}' for no camera on that arm")
    parser.add_argument("--camera-left", type=str, default=CAMERA_LEFT,
                        help=f"Left gripper camera serial, or '{NO_CAMERA}' for no camera on that arm")
    parser.add_argument("--camera-front", type=str, default=CAMERA_FRONT,
                        help=f"Overview camera serial, or '{NO_CAMERA}' for no overview images")
    parser.add_argument("--sides", nargs="+", choices=("right", "left"), default=list(RECORD_SIDES),
                        help=f"Arms to record (default: {' '.join(RECORD_SIDES)})")
    parser.add_argument("--camera-source", choices=("server", "direct"), default=CAMERA_SOURCE,
                        help=f"server = rby1kit-camera-server shared memory, direct = open the D405 (default: {CAMERA_SOURCE})")
    parser.add_argument("--gripper-host", type=str, default=GRIPPER_HOST,
                        help=f"UPC running rby1kit-gripper-server (default: {GRIPPER_HOST})")
    parser.add_argument("--fake-camera", action="store_true", help="Synthetic frames instead of the D405s")
    parser.add_argument("--cam-width", type=int, default=collect.CAM_WIDTH)
    parser.add_argument("--cam-height", type=int, default=collect.CAM_HEIGHT)
    parser.add_argument("--cam-fps", type=int, default=collect.CAM_FPS)
    parser.add_argument(
        "--no-gripper",
        action="store_true",
        help="Run without grippers (simulation, or when the gripper server is down).",
    )
    args = parser.parse_args()

    serials = {}
    for side, serial in (("right", args.camera_right), ("left", args.camera_left)):
        if side not in args.sides:
            continue
        if serial and serial.lower() != NO_CAMERA:
            serials[side] = serial
        else:
            logging.info("No camera on the %s arm -- it will record poses only.", side)
    if not args.fake_camera and len(serials) == 2 and args.camera_right == args.camera_left:
        logging.warning("Both arms are set to camera %s -- they will record the same view, "
                        "which is bench testing, not training data.", args.camera_right)
    if args.fake_camera:
        serials = {side: None for side in args.sides}
    if args.camera_front and args.camera_front.lower() != NO_CAMERA:
        serials[collect.FRONT] = None if args.fake_camera else args.camera_front
    else:
        logging.info("No overview camera -- episodes will have no front images.")

    collect_args = {
        "serials": serials,
        "fake": args.fake_camera,
        "dataset": args.dataset,
        "width": args.cam_width,
        "height": args.cam_height,
        "fps": args.cam_fps,
        "source": args.camera_source,
        "sides": tuple(args.sides),
    }
    teleop.main(
        args.address,
        args.model,
        args.power,
        args.servo,
        None if args.no_gripper else "remote",
        collect_args,
        gripper_host=args.gripper_host,
    )


if __name__ == "__main__":
    main()
