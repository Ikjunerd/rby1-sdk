# 실기 콜렉트 체크리스트 (`91_gamepad_collect.py`)

구성: **로봇 팔 = gRPC로 원격 제어**(시뮬과 동일), **그리퍼(Dynamixel) + 카메라(D405) = 제어 PC에 USB로 연결**.

팔 제어는 `--address`만 바뀌면 되고 코드 수정이 필요 없다. 문제는 그리퍼와 카메라다. 지금 코드는 둘 다 시뮬에서 한 번도 진짜로 돈 적이 없다(`--fake-camera --no-gripper`로만 실행했다).

---

## 0. 출발 전에 해결할 것 (현장 가기 전)

### ❗ 0-1. `pyrealsense2`가 설치돼 있지 않다

`00_helper_collect.py`는 import에 실패해도 조용히 넘어가고, 카메라를 열 때가 돼서야 `pyrealsense2 is not installed`로 죽는다.

```bash
python3 -m pip install --user --break-system-packages pyrealsense2
```

```bash
python3 -c "import pyrealsense2 as rs; print(rs.__version__)"
```

### ❗ 0-2. 그리퍼 포트 이름이 제어 PC와 안 맞는다

`00_helper.py`의 `Gripper`는 `rby.upc.GripperDeviceName` = **`/dev/rby1_gripper`** 를 연다. 이 이름은 로봇 UPC(온보드 PC)에 있는 udev 링크다. 제어 PC에 U2D2를 꽂으면 `/dev/ttyUSB0`처럼 잡히고 `/dev/rby1_gripper`는 생기지 않는다.

그러면 `Gripper bus unavailable ... trigger toggles disabled.` 에러가 **한 줄만 찍히고 텔레오프는 그대로 돈다.** 그리퍼 없이 녹화가 되니 로그를 꼭 확인해야 한다.

방법은 둘 중 하나다.

- **A. udev 심볼릭 링크** (코드 수정 없음). `/etc/udev/rules.d/99-u2d2.rules`에 이미 `ttyUSB*` 0666과 latency 1 규칙이 있다. 여기에 `SYMLINK+="rby1_gripper"`만 추가한다. 단, 이 규칙은 FTDI 장치 전부에 걸리니 FTDI 장치를 하나만 꽂을 때만 안전하다. 확실하게 하려면 U2D2 시리얼(`ATTRS{serial}`)로 좁힌다.
  ```bash
  udevadm info -a -n /dev/ttyUSB0 | grep -m1 'ATTRS{serial}'
  ```
  ```bash
  echo 'KERNEL=="ttyUSB*", DRIVERS=="ftdi_sio", MODE="0666", ATTR{device/latency_timer}="1", SYMLINK+="rby1_gripper"' | sudo tee /etc/udev/rules.d/99-u2d2.rules
  ```
  ```bash
  sudo udevadm control --reload && sudo udevadm trigger
  ```
- **B. 코드에 `--gripper-port` 인자 추가.** `91_gamepad_collect.py`의 사이트 설정에 `GRIPPER_PORT = "/dev/ttyUSB0"`을 두고 `Gripper(port)`로 넘긴다. 다른 PC로 옮길 때 이쪽이 더 명확하다.

→ 현장에서 U2D2를 꽂아봐야 포트가 확정된다. **A를 기본으로 하고 안 되면 B.**

### 0-3. 카메라 시리얼 두 개 확보

`CAMERA_RIGHT`와 `CAMERA_LEFT`가 둘 다 `409122271622`(벤치 카메라 한 대)로 돼 있다. 이대로 녹화하면 양팔 데이터에 같은 영상이 들어간다 → 학습용으로 쓸 수 없다.

- 시리얼은 sysfs 값이 아니라 **`rs.context().devices`** 로 확인한다(값이 다르다).
- 카메라가 없는 팔은 `none`으로 둔다(포즈만 기록된다).

---

## 1. 네트워크 (로봇 ↔ 제어 PC)

이 PC는 VM이 아니다(`systemd-detect-virt` → `none`). RUNNING.md 4장의 VMware 브리지 설정은 **해당 없다.** 유선 NIC은 `enp46s0`이다(지금은 DOWN).

- [ ] 로봇 랜선을 `enp46s0`(또는 USB 랜 어댑터)에 연결
- [ ] 로봇과 같은 대역 IP를 할당 (DHCP가 없으면):
  ```bash
  sudo ip addr add 192.168.30.100/24 dev enp46s0 && sudo ip link set enp46s0 up
  ```
- [ ] 연결 확인:
  ```bash
  ping -c 3 192.168.30.1
  ```
  ```bash
  nc -zv 192.168.30.1 50051
  ```
- [ ] 로봇 주소가 실제로 `192.168.30.1`인지 확인. 다르면 `91_gamepad_collect.py`의 `ADDRESS`를 고친다.
- [ ] `--model` 확인 (현재 `a`). 실제 장비가 `m`이나 `ub`면 바꾼다.
  ```bash
  cd ~/dev/rby1-sdk/examples/python && python3 01_hello_rby1.py --address 192.168.30.1:50051 --model a
  ```

---

## 2. 그리퍼 (제어 PC의 U2D2)

- [ ] U2D2를 꽂고 포트를 확인:
  ```bash
  ls -l /dev/ttyUSB* /dev/rby1_gripper
  ```
- [ ] 0-2 적용 후 `/dev/rby1_gripper`가 보이는지 확인
- [ ] 그리퍼 전원(Dynamixel 12V/24V)이 들어와 있는지 확인. U2D2만으로는 모터에 전원이 들어가지 않는다.
- [ ] Dynamixel 설정이 코드와 맞는지 확인: **ID 0 = 오른손, ID 1 = 왼손, 2 Mbps**. 다르면 `ID n is not responding`이 뜬다.
- [ ] ⚠️ 시작하면 **호밍으로 양손이 끝까지 열렸다 닫힌다.** 손가락 사이에 아무것도 두지 않는다.
- [ ] 로그에 `Grippers ready, both open.`이 찍히는지 확인. `Gripper bus unavailable`이 찍혔다면 그리퍼 없이 돌고 있는 것이다.
- [ ] LT = 오른손, RT = 왼손 토글이 실제 손과 맞는지 확인

---

## 3. 카메라 (제어 PC의 D405)

- [ ] 0-1 설치 확인
- [ ] 두 대 모두 USB 3 포트에 꽂는다. USB 2면 해상도/fps가 나오지 않는다.
- [ ] 시리얼 확인 → `CAMERA_RIGHT` / `CAMERA_LEFT`에 입력:
  ```bash
  python3 -c "import pyrealsense2 as rs; [print(d.get_info(rs.camera_info.name), d.get_info(rs.camera_info.serial_number)) for d in rs.context().devices]"
  ```
- [ ] 각 카메라 미리보기 (어느 쪽 팔인지, 밝기가 안정되는지):
  ```bash
  python3 92_camera_check.py --serial <시리얼>
  ```
- [ ] 두 대를 동시에 640x480@30으로 돌려도 프레임 드롭이 없는지 확인 (같은 USB 버스를 공유하면 드롭이 날 수 있다)
- 참고: `cv2` NumPy 경고는 무시해도 된다. 가짜 프레임에 글자를 찍을 때만 쓰인다.

---

## 4. 첫 실행 (안전)

- [ ] 주변 공간 확보, **비상정지 버튼에 손이 닿는 위치**
- [ ] 시작하자마자 전원/서보가 켜지고 **ready 자세로 4초간 이동**한다
- [ ] 처음에는 속도와 범위를 줄여 둔다: `00_helper.py`의 `BOX`(현재 ±0.35/0.35/0.30 m)와 선속도
- [ ] 실행:
  ```bash
  cd ~/dev/rby1-sdk/examples/python && python3 91_gamepad_collect.py
  ```
- [ ] 시작 로그에서 확인할 것: `Gamepad: ...`, `Grippers ready`, `Camera right: <시리얼>`, 그리고 **`sharing the right camera` 경고가 없을 것**

---

## 5. 녹화 테스트 (짧게 한 번)

- [ ] **Start** → 몇 초 움직이고 그리퍼를 한 번 토글 → **Start**. `Episode 1 saved (ts ...)`가 찍혀야 한다.
- [ ] 파일 확인 (팔마다 `imgs_`, `motions_`, `timestamps_`, `meta_`, `times_`):
  ```bash
  ls -la ~/dataset/rby-right-arm ~/dataset/rby-left-arm
  ```
- [ ] 영상으로 확인 (그리퍼 카메라 화면이 맞는지, 양팔 영상이 서로 다른지):
  ```bash
  python3 93_dataset_video.py --dataset ~/dataset
  ```
- [ ] `motions_*.npy`에 그리퍼 값이 NaN이 아니고 토글에 따라 바뀌는지 확인
- [ ] 문제가 없으면 본 녹화. 망친 에피소드는 녹화 중에 **Back**으로 버린다.

---

## 6. 끝나고

- [ ] Ctrl+C로 종료 (`Done.` 확인)
- [ ] `~/dataset` 백업
- [ ] 바꾼 설정(시리얼, 주소, 포트)을 커밋
