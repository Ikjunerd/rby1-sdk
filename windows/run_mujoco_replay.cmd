@echo off
rem Replay the KIMM episodes in MuJoCo. Arguments pass through, e.g.:
rem   windows\run_mujoco_replay.cmd prepare
rem   windows\run_mujoco_replay.cmd run --all --jobs 8
rem   windows\run_mujoco_replay.cmd run --episode 20261201_131907 --viewer
python "%~dp0run_mujoco_replay.py" %*
