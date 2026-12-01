@echo off
rem Launch the MuJoCo teleop on Windows. Arguments pass through, e.g.:
rem   windows\run_mujoco_teleop.cmd --convex
rem   windows\run_mujoco_teleop.cmd --probe
rem A .cmd file is not subject to PowerShell's execution policy, unlike a .ps1.
python "%~dp0run_mujoco_teleop.py" %*
