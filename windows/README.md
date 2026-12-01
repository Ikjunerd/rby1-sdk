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
