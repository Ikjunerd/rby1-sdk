"""Run examples/python/96_mujoco_replay.py on Windows (symlink -> junction fix).

    python windows\\run_mujoco_replay.py prepare
    python windows\\run_mujoco_replay.py run --all --jobs 8
    python windows\\run_mujoco_replay.py run --episode 20261201_131907 --viewer
"""

import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from run_mujoco_teleop import EXAMPLES, _patch_symlink  # noqa: E402

REPLAY = os.path.join(EXAMPLES, "96_mujoco_replay.py")

if __name__ == "__main__":
    if sys.platform == "win32":
        _patch_symlink()
    # --jobs starts child processes; they must come back through this launcher too.
    os.environ["RBY1_REPLAY_ENTRY"] = os.path.abspath(__file__)
    sys.argv[0] = REPLAY
    runpy.run_path(REPLAY, run_name="__main__")
