"""Xbox pad numbering under SDL/XInput on Windows, overriding 00_helper_joystick.py.

Linux xpad:      axes LX LY LT RX RY RT          buttons ... Back Start Guide LS RS (RS=10)
Windows XInput:  axes LX LY RX RY LT RT          buttons ... Back Start LS RS       (RS=9)

A/B/X/Y = 0/1/2/3, LB/RB = 4/5, Back/Start = 6/7 and the D-pad (hat 0) are the same on
both, so they are not listed. If a pad behaves oddly, run
    python windows\\run_mujoco_teleop.py --probe
and fix the numbers here.
"""

MAPPING = {
    "AX_RX": 2,        # right stick X: wrist yaw
    "AX_RY": 3,        # right stick Y: drive forward/back
    "AX_L2": 4,        # LT
    "AX_R2": 5,        # RT: gripper open/close
    "BTN_CAPTURE": 9,  # right stick click
}
