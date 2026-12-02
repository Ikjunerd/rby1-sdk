# Windows에서 MuJoCo 텔레옵 실행

`examples/python/95_mujoco_teleop.py`를 Windows에서 돌리는 래퍼다. 원본 스크립트는 고치지 않고, 실행할 때 이 프로세스 안에서만 두 가지를 바꾼다.

- **심볼릭 링크:** 원본은 `os.symlink`로 `assets/`, `custom/`를 임시 폴더에 연결한다. Windows에서는 관리자 권한이나 개발자 모드가 없으면 이게 실패한다. 그럴 때는 디렉터리 정션으로 대신 만든다(권한 필요 없음).
- **게임패드 번호:** `00_helper_joystick.py`는 리눅스 xpad 기준이다. Windows XInput 기준 번호는 `pad_mapping_windows.py`에 있다.

## 설치 (한 번만)

Python 3.12 이하가 필요하다. `mujoco==3.2.0`은 3.13 이상용 휠이 없다.

```powershell
python -m pip install "mujoco==3.2.0" rby1-sdk pygame numpy opencv-python
```

## 실행

```powershell
.\windows\run_mujoco_teleop.cmd
```

`.cmd`라서 PowerShell 실행 정책에 막히지 않는다. `python windows\run_mujoco_teleop.py`로 직접 실행해도 같다. 옵션은 원본과 같다(`--convex`, `--sdf`, `--demo`, `--headless`, `--no-camera`, `--no-objects`).

## 패드 번호 확인

```powershell
python windows\run_mujoco_teleop.py --probe
```

스틱을 움직이고 버튼을 누르면서 출력되는 번호를 보고, 다르면 `pad_mapping_windows.py`를 고친다.

# KIMM 수집 데이터 리플레이 (가상 조립)

`examples/python/96_mujoco_replay.py`를 Windows에서 돌리는 래퍼가 `run_mujoco_replay.cmd`다. 데이터는 `windows/dataset-kimm-rby1-for-mujoco/`(joints/motions/times npy·csv)를 읽는다. 명령 프롬프트에서 레포 폴더로 이동한 뒤 실행한다.

```
windows\run_mujoco_replay.cmd prepare
windows\run_mujoco_replay.cmd run --all --jobs 12
windows\run_mujoco_replay.cmd run --episode 20261201_131907 --viewer
windows\run_mujoco_replay.cmd run --episode 20261201_131907 --video replay_131907.mp4
```

- **prepare:** 데이터에서 테이블 높이와 에피소드별 퓨즈 위치/각도를 계산하고, 소켓·고정판을 놓는다. 결과는 씬 파일 3개(`rby1-sim/scene/custom/objects*.xml`)와 데이터 폴더의 `replay_setup.json`, `replay_fuse_poses.csv`에 쓴다. 조건을 바꿀 때만 다시 돌리면 된다.
- **run:** 기록된 왼팔 관절각과 그리퍼를 그대로 재생한다. 끝났을 때 퓨즈가 stud에 끼워졌는지(위치 3 mm, 높이 3 mm, 각도 5° 이내) 판정해서 `replay_results.csv`에 쓴다.
- **기본값 = 2026-12-02 최종 세팅 (150개 중 102개 성공):** 고정판 38 mm, 소켓 중심 (396.09, −32.81) mm·회전 182.32°, 잡는 위치는 놓는 순간 계산값 + stud 반대쪽 1 mm. 옵션 없이 `prepare`를 돌리면 이 세팅이 된다. 경위와 결과는 [MUJOCO_REPLAY_2026-12-02.md](../MUJOCO_REPLAY_2026-12-02.md).
- **prepare 옵션:** `--plate M`(고정판 높이), `--plate-auto`(놓는 높이에서 계산), `--grip-shift M`(잡는 위치 추가 이동), `--grip-center`(퓨즈 중심 기준으로 잡기), `--case-xy X Y`·`--case-yaw DEG`(소켓 위치), `--case-auto`(놓는 위치 평균으로 소켓 배치).
- **충돌 형상:** 기본은 sdf다. 프로세스마다 굽는 데 약 1분 걸린다. coacd는 stud 둘레가 메워져서 퓨즈가 stud 위에 얹히므로 조립 판정에 쓸 수 없다.
- **`--jobs N`:** 에피소드를 N개 프로세스로 나눠 돌린다. `--viewer`, `--video`와는 같이 못 쓴다.
- **성공한 에피소드 목록:** `windows/dataset-kimm-rby1-for-mujoco/replay_success_episodes.txt`.
