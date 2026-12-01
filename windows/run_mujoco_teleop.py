"""Run examples/python/95_mujoco_teleop.py on Windows without touching the original.

Two things differ from the Linux setup the script was written for, and both are fixed
here, in this process only, before the original script is run unchanged:

1. Symlinks. The script links assets/ and custom/ into a temp dir with os.symlink, which
   on Windows needs admin rights or Developer Mode. When that fails, a directory junction
   is made instead (no rights needed, and MuJoCo follows it like a normal folder).

2. Gamepad numbering. 00_helper_joystick.py uses the Linux xpad order. SDL on Windows
   (XInput) numbers an Xbox pad differently; see pad_mapping_windows.py.

All arguments are passed through, e.g.:
    python windows\\run_mujoco_teleop.py --convex
    python windows\\run_mujoco_teleop.py --probe      # check the pad numbering
"""

import importlib
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
EXAMPLES = os.path.join(REPO, "examples", "python")
TELEOP = os.path.join(EXAMPLES, "95_mujoco_teleop.py")


def _patch_symlink():
    import _winapi

    real_symlink = os.symlink

    def symlink_or_junction(src, dst, target_is_directory=False, **kwargs):
        try:
            real_symlink(src, dst, target_is_directory, **kwargs)
        except OSError:
            if not os.path.isdir(src):
                raise
            _winapi.CreateJunction(os.path.abspath(src), os.path.abspath(dst))

    os.symlink = symlink_or_junction


def _patch_joystick():
    sys.path.insert(0, HERE)
    sys.path.insert(0, EXAMPLES)
    from pad_mapping_windows import MAPPING

    # 95_mujoco_teleop.py imports this same module by name, so it gets the patched one.
    joystick = importlib.import_module("00_helper_joystick")
    for name, value in MAPPING.items():
        if not hasattr(joystick, name):
            raise AttributeError(f"00_helper_joystick has no {name}; pad_mapping_windows.py is stale")
        setattr(joystick, name, value)


if __name__ == "__main__":
    if sys.platform == "win32":
        _patch_symlink()
        _patch_joystick()
    sys.argv[0] = TELEOP
    runpy.run_path(TELEOP, run_name="__main__")
