# RB-Y1 SDK 실행 가이드

시뮬레이터를 띄우고 `examples/python`의 예제를 실행하기까지의 실전 메모.

- SDK 버전: `rby1-sdk 0.10.0` (Python)
- 시뮬레이터 이미지: `rby1-sim:nonroot` (원본 `rainbowroboticsofficial/rby1-sim:0.10.6-a_v1.2` 기반, 로컬 빌드)
- compose 파일: `~/GitHub/rby1-sdk/rby1-sim/docker-compose.sim.yaml`
- 기본 접속 주소: `localhost:50051` (gRPC)

---

## 1. Docker 설치 (최초 1회)

> **이미 Docker CE가 깔려 있다면 이 장은 통째로 건너뛴다.** 확인:
>
> ```bash
> docker --version && docker compose version && docker ps
> ```
>
> 셋 다 에러 없이 나오면 할 일이 없다.

Docker가 아예 없는 PC라면:

```bash
sudo apt update && sudo apt install -y docker.io docker-compose-v2 && sudo usermod -aG docker $USER
```

- `docker.io` : Docker 엔진 (우분투 공식 저장소 패키지)
- `docker-compose-v2` : `docker compose` 서브커맨드 제공 (하이픈 버전 `docker-compose`가 아니다)
- `usermod -aG docker $USER` : `sudo` 없이 docker를 쓰기 위해 현재 사용자를 `docker` 그룹에 추가

### ⚠️ `containerd.io : Conflicts: containerd` 에러가 나면

```
The following packages have unmet dependencies:
 containerd.io : Conflicts: containerd
E: Error, pkgProblemResolver::Resolve generated breaks ...
```

**이미 Docker 공식 저장소의 Docker CE가 깔려 있다는 뜻이다.** 우분투 패키지 `docker.io`는 `containerd`를 요구하는데, 공식 저장소의 `containerd.io`와 같은 자리를 두고 `Conflicts` 관계라 apt가 해결하지 못한다.

고칠 게 아니라 **설치 자체가 불필요한 상황**이다. 위 명령을 버리고 2장으로 간다. 굳이 `docker.io`를 쓰려면 docker-ce 계열을 전부 제거해야 하는데, 구버전으로 내려가는 거라 권하지 않는다.

현재 어느 쪽이 깔렸는지는:

```bash
dpkg -l | grep -E 'docker|containerd' | awk '{print $2, $3}'
```

`docker-ce` / `containerd.io` 가 보이면 공식 저장소판, `docker.io` 가 보이면 우분투판이다.

### 그룹 반영

`usermod`은 **새 로그인 세션부터** 적용된다. 로그아웃/재로그인 하거나, 지금 쓰는 터미널에서만 임시로 적용하려면:

```bash
newgrp docker
```

### 확인

```bash
docker --version && docker compose version && docker run --rm hello-world
```

`hello-world`가 `permission denied ... /var/run/docker.sock` 로 실패하면 그룹 반영이 안 된 것 — 재로그인 후 다시 시도한다.

서비스가 안 떠 있으면:

```bash
sudo systemctl enable --now docker
```

> 참고: 우분투 패키지 기준 `docker.io`는 Docker 29.1.3, `docker-compose-v2`는 Compose 2.40.3 을 설치한다.
> 현재 이 PC는 공식 저장소판 **Docker CE 29.7.1 + Compose v5.4.0** 이 `enabled` 상태로 돌고 있다.

---

## 2. 시뮬레이터 실행 (Docker)

```bash
docker start rby1-sim-rby1-sim-1
```

끝이다. **`xhost`를 칠 필요가 없다** — 컨테이너를 호스트와 같은 UID(1000)로 돌려서 X 접근 권한을 그대로 물려받게 해뒀다. 자세한 건 아래 [비root 실행](#비root-실행--xhost가-필요-없는-이유) 참고.

- 컨테이너는 `network_mode: host` 라서 시뮬레이터 gRPC 서버가 호스트의 `localhost:50051`에 그대로 열린다.
- 로그를 붙여서 보려면 `docker start -a rby1-sim-rby1-sim-1` 또는 `docker logs -f rby1-sim-rby1-sim-1`.

정지:

```bash
docker stop rby1-sim-rby1-sim-1
```

### 컨테이너를 새로 만들 때만 `up`

`up`은 **컨테이너를 새로 만드는** 명령이다. 최초 1회, 또는 compose 설정이나 `DISPLAY`가 바뀌었을 때만 쓴다.

```bash
cd ~/GitHub/rby1-sdk/rby1-sim && docker compose -f docker-compose.sim.yaml up -d --build
```

`--build`가 필요한 이유는 원본 이미지를 그대로 쓰지 않고 로컬 파생 이미지(`rby1-sim:nonroot`)를 빌드하기 때문이다. 원본 이미지 pull은 최초 빌드 때 한 번만 일어난다.

### 정지는 `stop`, `down`이 아니다

| 명령 | 컨테이너 | 다음 실행 |
|---|---|---|
| `docker stop rby1-sim-rby1-sim-1` | 남음 | `docker start` |
| `docker compose ... down` | **삭제됨** | `up --build` (재생성 필요) |

즉 `down`을 쓰면 매번 `up`을 해야 한다. 평소에는 `stop` / `start`로 돌리는 게 편하다.

### 부팅 시 자동 시작

compose 파일의 서비스에 재시작 정책을 넣고 한 번만 `up -d` 하면, 이후 재부팅해도 자동으로 올라온다.

```yaml
services:
  rby1-sim:
    restart: unless-stopped
```

또는 이미 만들어진 컨테이너에 바로 적용:

```bash
docker update --restart unless-stopped rby1-sim-rby1-sim-1
```

### 비root 실행 — `xhost`가 필요 없는 이유

X 서버의 접근 목록에는 로그인 사용자(`SI:localuser:ikjune`)만 올라와 있다. 컨테이너가 **root로 돌면** 여기 해당되지 않아서 매 세션 `xhost +SI:localuser:root` 를 쳐야 했다. `xhost`는 호스트 X 서버 쪽 설정이라 컨테이너 재사용과 무관하게 X 세션(로그인/재부팅)마다 초기화되기 때문이다.

컨테이너를 UID 1000으로 돌리면 이미 허용된 사용자로 붙으므로 `xhost` 자체가 불필요해진다. 다만 `user: "1000:1000"` 한 줄로는 안 되고 두 군데가 더 걸린다:

| 증상 | 원인 | 해결 |
|---|---|---|
| `Permission denied [/root/exe/app]` | 앱이 `/root` 밑에 있는데 `/root`가 `drwx------` | 파생 이미지에서 `chmod 755 /root` |
| 즉시 크래시 (`Exited (139)`), 로그에 `cannot create directory: //.rby1` | UID 1000이 `/etc/passwd`에 없어 `HOME=/`로 잡힘 | `HOME=/tmp` 지정 |

`/dev/dri` 접근을 위해 호스트 GID(video=44, render=992)를 `group_add`로 넣는다. **이름이 아니라 숫자로** 박아야 한다 — 이름은 컨테이너 안 `/etc/group` 기준으로 해석돼서 어긋난다.

알아둘 점:

- `HOME=/tmp`라 시뮬레이터 상태가 컨테이너 안 `/tmp/.rby1`에 쌓인다. `stop`/`start`로는 유지되고 컨테이너를 지우면 사라지는데, root로 돌 때 `/root/.rby1`이던 것과 같은 성질이라 달라지는 건 없다.
- UID를 1000으로 박았으니 다른 사용자 계정에서는 그대로 쓸 수 없다.

root로 돌리는 원래 방식으로 되돌리려면 compose에서 `build` / `user` / `group_add` / `HOME`을 빼고 `image`를 원본으로 되돌린 뒤, 매 세션 아래를 실행하면 된다:

```bash
xhost +SI:localuser:root
```

### `DISPLAY` 주의

`DISPLAY` 값은 **컨테이너 생성 시점**에 박힌다 (현재 `:0`, 이전 세션에서는 `:1` 이었다). 나중에 `DISPLAY`가 바뀌면 `start`로는 반영되지 않으니 컨테이너를 지우고 `up`으로 다시 만들어야 한다. `up`을 실행하는 터미널에서 `echo $DISPLAY`를 먼저 확인할 것.

### 파일 내용 (`~/GitHub/rby1-sdk/rby1-sim/`)

`Dockerfile`:

```dockerfile
FROM rainbowroboticsofficial/rby1-sim:0.10.6-a_v1.2
RUN chmod 755 /root
```

`docker-compose.sim.yaml`:

```yaml
services:
  rby1-sim:
    build: .
    image: rby1-sim:nonroot
    user: "1000:1000"
    group_add: ["44", "992"]   # video, render (호스트 GID)
    environment:
      - DISPLAY=${DISPLAY}
      - HOME=/tmp
    volumes:
      - /tmp/.X11-unix:/tmp/.X11-unix
    devices:
      - /dev/dri:/dev/dri
    network_mode: host
```

### 씬에 객체(STL) 추가

앱은 항상 `/root/exe/app/models/rby1a/mujoco/model_v1.2.xml` 을 읽는다. compose 가 `rby1-sim/scene/model_v1.2.xml`(원본 + `custom/objects.xml` include 한 줄)과 `rby1-sim/scene/custom/` 을 그 자리에 마운트한다.

- 객체 정의: `rby1-sim/scene/custom/objects.xml` (메시 경로, 위치, 질량, 충돌)
- 메시: `rby1-sim/scene/custom/meshes/` — **binary STL 만 된다.** ASCII 면 `python3 rby1-sim/scene/stl_to_binary.py 파일.stl`
- mm 단위 CAD 출력이면 `scale="0.001 0.001 0.001"`
- 수정 후 `docker restart rby1-sim-rby1-sim-1` 로 반영

#### 충돌 형상 세 벌 (`--collider`)

MuJoCo 는 `type="mesh"` 충돌을 **항상 볼록껍질로** 바꾼다. 케이스의 움푹한 곳이나 퓨즈의 구멍이 전부 메워진 통짜가 되므로, 물건을 안에 끼워 넣는 작업은 그대로는 안 된다. 그래서 같은 물체를 세 가지로 둔다 (`95_mujoco_teleop.py --collider`).

| 옵션 | 파일 | 충돌 형상 | 시작 | 물리 속도 | 홈에 들어감 |
|---|---|---|---|---|---|
| `coacd` (기본) | `custom/objects_coacd.xml` | 케이스 = CoACD 볼록 조각 498 개, 퓨즈 = SDF | 13초 | 실시간 2.4배 | 5곳 중 3곳 |
| `sdf` | `custom/objects_sdf.xml` | 둘 다 메시 형상 그대로 (SDF) | 80초 | 실시간 1.9배 | 5곳 중 5곳 |
| `convex` | `custom/objects.xml` | 볼록껍질 / 박스 근사 | 즉시 | 실시간 6.5배 | 없음 (0곳) |

`--sdf`, `--convex` 는 각각의 줄임말이다. 컨테이너(`model_v1.2.xml`)는 항상 `objects.xml` 을 읽는다 — 컨테이너 앱이 sdf 플러그인을 로드하는지 확인되지 않았다.

퓨즈만 SDF 인 이유는, CoACD 로 쪼개면 조각 경계에서 쥔 퓨즈가 옮기는 중에 빠져나오기 때문이다 (threshold 0.05 / 0.15 / 0.3 전부 실패). 케이스는 고정물이라 조각으로 충분하다.

**`objects_coacd.xml` 은 생성물이다.** STL 이나 위치를 바꾸면 다시 만든다:

```bash
pip install coacd && python3 rby1-sim/scene/coacd_decompose.py --threshold 0.03
```

위치·자세·마찰은 `objects.xml` 에서 읽어오므로 거기만 고치면 된다. `objects_sdf.xml` 은 손으로 쓴 파일이라 **위치를 바꿨으면 같이 고쳐야 한다.**

SDF 는 `mujoco.sdf.sdflib` 플러그인이 메시에서 부호거리장을 구워 쓰는 방식이라 분해가 필요 없다. 대신 실행할 때마다 굽고(캐시 없음) 해상도 옵션도 없다. 케이스 STL 처럼 비매니폴드 엣지가 있는 메시는 `mesh is not watertight` 경고가 뜬다 — 그대로 동작하지만 얇은 벽 근처에서 부호가 틀릴 여지는 있다.

### X 인증 (Wayland 세션)

GNOME Wayland 의 Xwayland 는 `SI:localuser` 허용 없이 쿠키 인증만 받는 경우가 있다 (`xhost` 출력에 사용자가 없음 → `ERROR: Could not initialize GLFW`). 그래서 `/run/user/1000` 을 읽기 전용으로 붙이고 기동 시 `.mutter-Xwaylandauth.*` 를 `XAUTHORITY` 로 잡는다 (compose `command`). 쿠키 파일명이 로그인마다 바뀌어도 재생성 없이 동작한다. 이 래퍼에서 exec 하려고 Dockerfile 에서 `app_main` 도 755 로 연다.

### 창을 닫으면 `Exited (139)`

시뮬레이터 창을 X 로 닫으면 앱이 세그폴트로 끝난다. 크래시가 아니라 정상 종료로 보면 된다 — `docker start` 로 다시 띄운다.

### 상태 확인

```bash
docker ps
```

```bash
python3 -c "import rby1_sdk as rby; r=rby.create_robot('localhost:50051','a'); print(r.connect()); print(r.get_robot_info())"
```

---

## 3. 예제 실행 방법

### 중요: 반드시 `examples/python` 안에서 실행

예제들이 `importlib.import_module("00_helper")`로 헬퍼를 불러오기 때문에, 다른 디렉토리에서 실행하면 import가 깨진다.

```bash
cd ~/GitHub/rby1-sdk/examples/python
python3 01_hello_rby1.py --address localhost:50051
```

레포 루트에서 돌리고 싶다면 경로를 잡아준다:

```bash
PYTHONPATH=examples/python python3 examples/python/01_hello_rby1.py --address localhost:50051
```

### 공통 인자

| 인자 | 설명 | 기본값 |
|---|---|---|
| `--address` | 로봇/시뮬레이터 gRPC 주소 | 없음 (대부분 필수) |
| `--model` | 로봇 모델: `a`, `m`, `ub` (대소문자 무시) | `a` |
| `--power` | 전원 장치 이름 정규식 | `.*` |
| `--servo` | 서보 이름 정규식 | `.*` |

실기 로봇은 `--address <로봇IP>:50051` 로 바꾸기만 하면 된다.

### 헬퍼가 해주는 것 (`00_helper.py`)

`initialize_robot(address, model, power, servo)` 한 방에:

1. `connect()`
2. `power_on()` (꺼져 있으면)
3. `servo_on()` (꺼져 있으면)
4. Control Manager가 Major/MinorFault면 `reset_fault_control_manager()`
5. `enable_control_manager()`

`movej(robot, torso=, right_arm=, left_arm=, minimum_time=)` 로 관절 위치 이동.

---

## 4. 실제 로봇에 연결하기

### SDK 쪽은 바꿀 게 없다

SDK는 gRPC로만 로봇과 통신한다. 시뮬레이터든 실기든 **`--address`만 바꾸면 끝**이다.

```bash
python3 01_hello_rby1.py --address 192.168.30.1:50051 --model a
```

`192.168.30.1:50051` 은 예제 주석들이 공통으로 쓰는 RB-Y1 UPC(온보드 PC) 주소다. 실제 값은 로봇 설정에 따라 다를 수 있으니 장비 문서/UPC 설정으로 확인한다.

### 네트워크 준비 — 이 PC는 VMware VM이다

확인된 현재 환경:

| 항목 | 값 |
|---|---|
| 가상화 | VMware (`systemd-detect-virt` → `vmware`) |
| NIC | `ens33`, MAC `00:0c:29:...` (VMware 가상 NIC) |
| IP | `192.168.89.142/24` (VMware NAT 대역) |

**호스트에 랜선을 꽂는 것만으로는 로봇이 보이지 않는다.** NAT 대역에 갇혀 있어서 `192.168.30.x`로 라우팅되지 않는다. 둘 중 하나가 필요하다:

1. **Bridged 모드** — VM 설정 > Network Adapter > `Bridged (Automatic)`. 로봇이 연결된 물리 NIC를 지정하는 게 확실하다.
2. **물리 NIC 패스스루** — 로봇 전용 랜카드를 VM에 직접 붙인다.

그다음 게스트 쪽 인터페이스를 로봇과 같은 대역에 올린다 (DHCP가 없으면 고정 IP):

```bash
sudo ip addr add 192.168.30.100/24 dev ens33
```

영구 설정은 netplan 또는 NetworkManager로 잡는다.

### 연결 확인 순서

```bash
ip -br addr
```

```bash
ping -c 3 192.168.30.1
```

```bash
nc -zv 192.168.30.1 50051
```

```bash
cd ~/GitHub/rby1-sdk/examples/python && python3 01_hello_rby1.py --address 192.168.30.1:50051 --model a
```

`ping`은 되는데 `nc`가 막히면 로봇 쪽 RPC 서버가 안 떠 있거나 방화벽 문제다.

### 실기에서 달라지는 점

- **모델을 맞춰야 한다.** `--model` 은 실제 장비에 맞게 `a` / `m` / `ub`.
- **[5. 예제 목록](#5-예제-목록)의 🚫 항목이 이제 동작한다.** PID 게인, Wi-Fi, 리더암, 시리얼 장치 등은 원래 실기 전용이다.
- **전원 / 서보 / 브레이크 / 비상정지가 실재한다.** `initialize_robot()`이 전원과 서보를 자동으로 켜므로, 실행 즉시 로봇에 힘이 들어간다.
- **⚠️ 예제는 실제로 팔이 움직인다.** 주변 공간을 확보하고, 비상정지 버튼에 손이 닿는 위치에서 실행한다.
- 게임패드 텔레오퍼레이션은 시작하자마자 ready 자세로 4초간 이동한다. 처음에는 `_LIN_SPEED` / `_BOX` 를 줄여 놓고 시작하는 게 안전하다.

---

## 5. 예제 목록

> ⚠️ 표시는 로봇이 움직이므로 **주변 공간 확보 후** 실행.
> 🚫 표시는 실기 전용 — 시뮬레이터에서는 동작하지 않는다.

| 파일 | 내용 | 비고 |
|---|---|---|
| `01_hello_rby1.py` | 연결 및 로봇 정보 출력 | 첫 동작 확인용 |
| `02_robot_model_setting.py` | 모델 설정 | |
| `03_robot_state.py` | 상태 1회 조회 | |
| `04_robot_state_stream.py` | 상태 스트리밍 | |
| `05_parameter.py` | 파라미터 조회/설정 | |
| `06_state_tool_flange.py` | 툴 플랜지 상태 | |
| `07_power.py` | 전원 제어 | |
| `08_check_firmware_version.py` | 펌웨어 버전 | |
| `09_get_pid_gain.py` | PID 게인 읽기 | 🚫 |
| `10_set_pid_gain.py` | PID 게인 쓰기 | 🚫 주의 |
| `11_factory_default_pid_gain.py` | PID 공장값 복원 | 🚫 |
| `12_led.py` | LED 제어 | |
| `13_set_system_time.py` | 시스템 시간 설정 | |
| `14_wifi.py` | Wi-Fi 설정 | 🚫 |
| `15_log.py` / `16_log_stream.py` / `17_fault_log.py` | 로그 조회/스트리밍/폴트 로그 | |
| `18_dynamics_modeling.py` | 동역학 모델링 (로봇 불필요) | `--address` 없음 |
| `19_dynamics_robot.py` | 실로봇 동역학/FK | |
| `20_leader_arm_state_check.py` | 리더암 상태 | 🚫 |
| `21_record.py` / `22_replay.py` | 모션 기록 / 재생 | |
| `23_zero_pose.py` | 제로 포즈 | |
| `24_demo_motion.py` | 데모 모션 | ⚠️ |
| `25_wiggle_motion.py` | 위글 모션 | ⚠️ |
| `26_cancel_control.py` | 명령 취소 | |
| `27_collisions.py` | 충돌 체크 | |
| `28_cartesian_impedance_control.py` | 카테시안 임피던스 제어 | |
| `29_joint_impedance_control.py` | 관절 임피던스 제어 | |
| `30_joint_group_command.py` | 관절 그룹 명령 | 🚫 |
| `31_multi_controls.py` | 다중 제어 | |
| `32_command_stream.py` | 명령 스트리밍 | ⚠️ |
| `33_cartesian_command_stream.py` | 카테시안 명령 스트리밍 | ⚠️ |
| `34_real_time_control.py` | 실시간 제어 | |
| `35_leader_arm_teleop_with_monitor.py` | 리더암 텔레오퍼레이션 | 🚫 |
| `36_brake_test.py` | 브레이크 테스트 | ⚠️ |
| `37_mobile_test.py` | 모바일 베이스 주행 | ⚠️ |
| `38_rpc_serial_device.py` / `39_rpc_serial_communication.py` | 시리얼 장치/통신 | 🚫 |
| `90_gamepad_teleop.py` | 게임패드 텔레오퍼레이션 (오른팔) | ⚠️ 아래 참고 |

---

## 6. 게임패드 텔레오퍼레이션 (`90_gamepad_teleop.py`)

오른팔 엔드이펙터를 게임패드로 카테시안 델타 제어한다. 시작 시 팔을 ready 자세로 4초간 이동시킨 뒤 20 Hz로 목표 포즈를 스트리밍한다.

### 실행

```bash
cd ~/GitHub/rby1-sdk/examples/python
python3 90_gamepad_teleop.py --address localhost:50051 --model a
```

### 조작

| 입력 | 동작 |
|---|---|
| 왼쪽 스틱 | EE x / y 이동 (위=+x, 왼쪽=+y) |
| 오른쪽 스틱 X | 툴 z축 기준 요(yaw) 회전 |
| ZR / R2 | EE z 상승 |
| ZL / L2 | EE z 하강 |
| Ctrl+C | 정지 |

안전장치: 시작 위치 기준 ±(0.35, 0.35, 0.30) m 박스 안으로 목표가 클램프된다. 속도는 스틱 최대 기준 0.15 m/s, 요 1.0 rad/s.

### 패드 연결 확인

```bash
ls -l /dev/input/js*
```

```bash
python3 -c "import pygame; pygame.init(); pygame.joystick.init(); j=pygame.joystick.Joystick(0); j.init(); print(j.get_name(), j.get_numaxes(), 'axes', j.get_numbuttons(), 'buttons')"
```

매핑을 눈으로 확인하려면 (축/버튼 실시간 출력):

```bash
python3 90_gamepad_teleop.py --probe
```

### 컨트롤러별 트리거 매핑

스크립트가 패드 종류를 자동 감지한다 (`make_trigger_reader()`).

- **Xbox / DualShock 등 (축 6개 이상)** → 트리거는 아날로그 축 4, 5. 누른 정도에 비례해 속도가 나온다.
- **Nintendo Pro Controller (`hid-nintendo`, 축 4개 / 버튼 14개)** → ZL/ZR이 **디지털 버튼 7, 8**. 축이 4개(LX, LY, RX, RY)뿐이라 z축은 on/off 풀스피드로만 움직인다. D-pad는 hat으로 올라온다.

기동 시 로그로 어느 쪽이 잡혔는지 확인할 수 있다:

```
INFO - Gamepad: Nintendo Co., Ltd. Pro Controller (4 axes, 14 buttons)
INFO - Triggers: digital buttons 7/8
```

### 그리퍼까지 시뮬에서 움직이려면 (`95_mujoco_teleop.py`)

시뮬 컨테이너는 그리퍼를 못 움직인다. 모델에 핑거 조인트는 있지만 구동기가 없고, `GripperCommandService`는 요청을 로그만 찍고 OK를 돌려준다. 그래서 `95_mujoco_teleop.py`는 컨테이너 대신 **MuJoCo를 로컬에서 직접** 돌린다. 같은 rby1a v1.2 모델과 `rby1-sim/scene/custom/` 객체를 쓰고, 양손에 그리퍼 구동기를 추가했다.

- SDK/gRPC를 거치지 않는다. 컨테이너가 꺼져 있어도 되고, `--address`는 없다.
- 조작은 90번과 같다. 추가로 **LT/RT가 실제로 핑거를 여닫고**(열림 106 mm, 닫힘 6 mm, 파지력 60 N), **Back**은 ready 자세로 복귀한다.
- 원본 `rby1_v1.2.xml`은 왼손 `ee_finger_l2`에 180° 회전이 빠져 있어서 왼손 간격이 변하지 않는다. 스크립트가 임시 복사본에서만 이를 고친다(URDF 배치 기준).
- **A 버튼을 누르고 있으면 미세 모드**: 스텝이 20 mm -> **2 mm**, 손목 회전은 5.7° -> 1.7°. 퓨즈 폭이 19.4 mm 라 패드가 중심에서 ±2~3 mm 안에 들어와야 하는데, 20 mm 격자로는 맞출 수가 없다. 집는 높이도 ±3 mm 창이라 같은 이유로 필요하다. 모드가 바뀌면 로그에 한 줄 찍힌다.
- **바퀴로 베이스를 몰 수 있다.** 오른쪽 스틱 Y 가 앞뒤, D-pad 좌우가 제자리 회전이다 (팔 조작과 달리 누르고 있는 동안 계속 간다). 실측 0.15 m/s, 25°/s.
  - 팔 목표점을 베이스 기준으로 바꿔서, 로봇이 움직이면 작업 공간이 통째로 따라온다 (0.5 m 전진 시 손도 정확히 0.5 m 이동, 상대 오차 0.1 mm). 팔만으로 안 닿으면 몰고 가서 닿게 하면 된다.
  - 베이스는 더 이상 월드에 용접돼 있지 않다. 앞바퀴 두 개와 **뒤쪽 캐스터 두 개**(패치로 추가)로 선다. 원래는 베이스 뒤 평평한 바닥면이 끌리면서 570 N 짜리 마찰이 걸려 바퀴가 헛돌았다.
  - 단, **지금 배치에서는 앞으로 2.7 cm 밖에 못 간다** — 테이블이 로봇에 바짝 붙어 있어서 ready 자세의 팔이 상판 모서리에 바로 닿는다. 바퀴로 reach 를 늘리려면 테이블을 뒤로 물려야 한다.
- 오른손목에 **Intel RealSense D405** 가 붙어 있다. 그리퍼와 정확히 같은 방향(EE 바디의 -Z)을 보고, 화각은 D405 그대로 87° x 58° (16:9, fovy 58). 실행하면 `D405 right gripper` 창에 640x360 컬러 영상이 15 fps 로 뜬다. 그 창에서 Esc 를 누르면 영상 창만 닫히고 시뮬은 계속 돈다. 필요 없으면 `--no-camera`.
  - 하우징(42x42x23 mm)은 **보이기만 하고 충돌하지 않는다.** 충돌을 켜면 튜닝해 둔 파지가 달라진다.
  - 그리퍼 옆면(-y 로 45 mm)에 달려 있어서, 축과 나란히 보는 대신 파지 지점이 화면 중앙이 아니라 위쪽에 잡힌다. 중앙에 두려면 20~30° 안쪽으로 기울여야 하는데 그러면 "그리퍼와 같은 방향"이 아니게 된다.
- 녹화(`--collect`)는 아직 연결돼 있지 않다.

#### 다른 PC에서 처음 셋업하기

Docker와 시뮬 컨테이너는 **필요 없다**. Python 패키지만 맞추면 된다. 기준 환경은 Ubuntu와 Python 3.12다.

**1) 레포 받기.** 모델(`models/rby1a/mujoco`)과 씬(`rby1-sim/scene/custom/`, STL 포함)이 레포에 들어 있다. 스크립트는 자기 위치를 기준으로 레포를 찾으므로 clone 위치는 상관없다.

```bash
git clone https://github.com/Ikjunerd/rby1-sdk.git ~/GitHub/rby1-sdk
```

이미 받아 둔 PC라면 `git pull`만 하면 된다.

**2) Python 버전 확인.** `mujoco==3.2.0`은 Python 3.12까지만 휠이 있다. 3.13 이상이면 설치가 안 된다(그때는 3.12 venv/conda를 따로 만든다).

```bash
python3 --version
```

**3) 패키지 설치.** `00_helper.py`가 맨 위에서 `rby1_sdk`를 import하므로, SDK 연결을 안 써도 `rby1-sdk`는 깔려 있어야 한다.

```bash
python3 -m pip install --user --break-system-packages "mujoco==3.2.0" rby1-sdk pygame numpy
```

venv 안이라면 `--user --break-system-packages` 없이 `pip install ...`로 설치한다.

**MuJoCo 버전은 반드시 3.2.0이다.** 4.x는 이 모델을 거부한다(`WHEEL/geoms.xml already included`). 시뮬 컨테이너도 3.2.0이다. 이미 4.x가 깔려 있었다면 지우고 폴더까지 정리한 뒤 다시 설치한다. 남은 플러그인 `.so` 때문에 `libmujoco.so.4.x: cannot open shared object file` 에러가 난다.

```bash
python3 -m pip uninstall -y --break-system-packages mujoco && rm -rf ~/.local/lib/python3.12/site-packages/mujoco
```

**4) 설치 확인.**

```bash
python3 -c "import mujoco, rby1_sdk, pygame; print(mujoco.__version__)"
```

`3.2.0`이 나오면 된다.

**5) 창 없이 동작 확인.** 화면이 없는 PC에서도 된다.

```bash
cd ~/GitHub/rby1-sdk/examples/python && python3 95_mujoco_teleop.py --demo --headless
```

마지막 줄 근처에 다음과 같이 나오면 정상이다. 손가락 간격은 열림 106 mm, 닫힘 6 mm다.

```
right: tracking error 0.0 mm, finger gap 106.0 mm
left: tracking error 0.0 mm, finger gap 106.0 mm
```

**6) 뷰어로 데모 보기.** 약 8.5초 동안 그리퍼 여닫기, 오른팔 이동, ready 복귀가 자동으로 실행된다. 끝나도 창은 남아 있으니 창을 닫거나 Ctrl+C로 끝낸다.

```bash
python3 95_mujoco_teleop.py --demo
```

**7) 게임패드.** 연결 확인(`lsusb`에 패드 이름이 보여야 한다) → 매핑 확인 → 실행 순서다. VMware VM이면 먼저 **VM → Removable Devices → (패드) → Connect**로 패드를 VM에 넘겨야 한다.

```bash
lsusb | grep -viE "hub|vmware"
```

```bash
python3 95_mujoco_teleop.py --probe
```

```bash
python3 95_mujoco_teleop.py
```

옵션: `--no-objects`는 테이블과 객체를 빼고 로봇만 띄운다.

#### 문제가 생기면

| 증상 | 원인 / 조치 |
|---|---|
| `XML Error: File '.../WHEEL/geoms.xml' already included` | MuJoCo 4.x다. 3.2.0으로 다시 설치한다(위 3번). |
| `libmujoco.so.4.x.x: cannot open shared object file` | 4.x를 지운 뒤 폴더가 남았다. `rm -rf` 후 재설치한다. |
| `No matching distribution found for mujoco==3.2.0` | Python 3.13 이상이다. 3.12 환경을 쓴다. |
| `No module named 'rby1_sdk'` | `pip install rby1-sdk`. |
| `No gamepad found` | 패드가 OS에 안 잡혔다. VMware면 Removable Devices에서 Connect한다. `--demo`는 패드 없이 된다. |
| `GLFWError: Wayland: The platform does not provide the window position` | 경고일 뿐이다. 무시해도 된다. |
| 창이 안 뜬다 (SSH 등) | 디스플레이가 없다. `--headless`로만 돌릴 수 있다. |
| `left finger patch no longer applies` | 레포의 `rby1_v1.2.xml`이 바뀌었다. 스크립트의 `_LEFT_FINGER_FIX`를 새 내용에 맞춘다. |

Windows는 실행할 때 임시 폴더에 심볼릭 링크를 만들다가 실패할 수 있고(개발자 모드 필요), macOS는 뷰어를 `python3` 대신 `mjpython`으로 실행해야 한다. 둘 다 확인하지 않았다.

---

## 7. 트러블슈팅

### `pygame.error: Invalid joystick axis`

패드에 해당 축이 없는 경우. Pro Controller처럼 축이 4개뿐인 패드에 아날로그 트리거(축 4/5)를 읽으려 할 때 발생한다. 현재 스크립트는 자동 분기하므로 뜨지 않아야 하며, 다른 패드에서 나면 `--probe`로 실제 인덱스를 확인해 `_AX_*` / `_BTN_*` 상수를 고친다.

### `No gamepad found`

- `ls -l /dev/input/js*` 로 장치 존재 확인
- VM(VMware 등)이면 USB 패스스루가 게스트로 연결됐는지 확인
- 블루투스 대신 USB 유선으로 연결하면 대체로 인식이 안정적

### 시뮬레이터 창이 안 뜬다

- `echo $DISPLAY` 가 비어 있지 않은지, 컨테이너에 박힌 값과 같은지 확인:
  `docker inspect rby1-sim-rby1-sim-1 --format '{{.Config.Env}}'`
  다르면 컨테이너를 지우고 `up --build`로 다시 만든다
- 컨테이너가 root로 돌고 있다면 `xhost +SI:localuser:root` 필요 (현재 구성은 UID 1000이라 불필요)
- GPU 노드 확인: `ls /dev/dri`
- Wayland 세션이면 Xwayland가 있어야 함

### 연결 실패 (`Failed to connect robot`)

- 시뮬레이터 컨테이너가 떠 있는지: `docker ps`
- 포트 확인: `ss -ltnp | grep 50051`
- 주소 오타 확인 — 포트까지 붙여야 한다 (`localhost:50051`)

### Control Manager 폴트

`initialize_robot()`이 Major/MinorFault를 자동 리셋하지만, 계속 폴트가 나면 `17_fault_log.py`로 원인을 확인한다.

```bash
python3 17_fault_log.py --address localhost:50051
```

### 로봇이 움직이지 않는다

전원/서보/Control Manager 순서로 확인. `07_power.py`, `03_robot_state.py`로 상태를 먼저 본다.

---

## 8. SDK 설치 / 재설치

```bash
pip install rby1-sdk
```

이 레포 소스로 설치:

```bash
pip install .
```

C++ 빌드는 루트 [README.md](README.md) 참고 (Conan + CMake).
