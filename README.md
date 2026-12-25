<h1 align="center">Go2 보행과 SO-Arm 원격 조작</h1>
<p align="center"><strong>Isaac Sim · Isaac Lab · LeRobot · ZeroMQ</strong></p>

실물 리더 암을 움직이면 Isaac Sim 속 Go2가 걸으면서 팔 자세를 따라갑니다. 팔과 그리퍼는 리더 암이, 다리 12개 관절은 학습한 보행 정책이 담당합니다.

![실물 리더 암에서 받은 6개 목표와 Go2 정책이 계산한 12개 다리 목표를 시뮬레이터에서 결합합니다.](docs/figures/overview.svg)

## 서랍 손잡이에 접근하는 장면

[![서랍에 다가가는 Go2와 SO-Arm의 동작을 외부와 손목·전방 카메라에서 동시에 본 장면](docs/media/go2-drawer.webp)](https://www.youtube.com/watch?v=bWUnrUJJQKc)

**[YouTube에서 보기 · 26초](https://www.youtube.com/watch?v=bWUnrUJJQKc)** · [사람이 조종한 시연 · 0:19](https://www.youtube.com/watch?v=bWUnrUJJQKc&t=19s) · [MP4 내려받기](https://github.com/yr99032536-hue/go2-so-arm/raw/refs/heads/main/docs/media/go2-drawer.mp4)

왼쪽에서 Go2가 몸을 옮기고 팔을 뻗을 때, 오른쪽 위 손목 카메라에서 집게와 손잡이 사이의 거리가 어떻게 달라지는지 보세요. 오른쪽 아래는 몸체에 달린 전방 카메라입니다.

19초부터는 사람이 리더 암으로 조종한 별도 시연입니다. 같은 순간을 두 카메라로 촬영해 나란히 배치했습니다.

## 보행 중에도 팔 자세를 유지하는 방법

보행 정책이 관절 목표를 갱신할 때 팔 명령까지 덮어쓰면, 리더 암에서 데이터를 받아도 시뮬레이션의 팔이 움직이지 않을 수 있습니다. [시뮬레이터](src/sim/go2_soarm.py)는 최신 팔 목표를 따로 보관했다가 다리 목표를 계산한 뒤 해당 관절에 다시 적용합니다.

| 단계 | 담당 코드 | 확인할 내용 |
|---|---|---|
| 실물 입력 | [리더 브리지](soarm_nbv/leader_teleop_bridge.py) | LeRobot 보정 ID와 시리얼 포트 |
| 명령 전달 | [ZMQ 송수신](soarm_nbv/zmq_bridge.py) | 기본 포트 `5556`과 중복 실행 여부 |
| 각도 처리 | [관절 유틸리티](soarm_nbv/safety.py) | 각도 제한, 평활화와 단위 변환 |
| 동작 확인 | [실험 기록](docs/teleoperation-notes.md) | 목표 각도와 실제 시뮬레이션 각도의 차이 |

## 실행 준비

이 저장소는 그리퍼를 포함한 6개 목표값을 다루는 초기 실험입니다. Go2와 SO-Arm을 결합한 URDF 및 메시, 보행 정책 파일, 실물 리더 암의 LeRobot 보정값은 별도로 준비해야 합니다.

- 시뮬레이터 환경에는 Isaac Sim, Isaac Lab, PyTorch, NumPy, pyzmq가 필요합니다.
- 리더 암 환경에는 LeRobot의 `so_leader` 모듈, NumPy, pyzmq가 필요합니다. 소스 체크아웃을 사용한다면 `LEROBOT_SRC`에 해당 프로젝트의 `src` 경로를 지정할 수 있습니다.
- 보행 정책은 관측값 247개를 받는 Go2 rough 환경의 TorchScript 모델을 사용합니다.

## 로컬 파일 위치

기본 위치는 저장소 루트를 기준으로 합니다. 다른 곳에 파일을 보관한다면 환경변수에 절대 경로를 지정하세요. 실행 시 URDF와 정책 파일이 없으면 시뮬레이터를 시작하기 전에 누락된 경로를 표시합니다.

| 항목 | 기본 위치 | 환경변수 |
|---|---|---|
| 로봇 모델 | `assets/urdf/go2_with_so_arm.urdf` | `GO2_SOARM_URDF` |
| 보행 모델 | `checkpoints/go2_rough/policy.pt` | `GO2_POLICY_PATH` |
| 리더 암 Python | `~/miniconda3/envs/lerobot/bin/python` | `LEROBOT_PYTHON` |
| 선택적 LeRobot 소스 | `lerobot/src` 또는 설치된 패키지 | `LEROBOT_SRC` |

## 시뮬레이션과 리더 암 함께 실행하기

저장소 루트에서 아래 예시 경로를 실제 파일 위치로 바꿉니다. `--leader_id`는 저장된 보정 ID와 일치해야 합니다.

```bash
export GO2_SOARM_URDF="/path/to/go2_with_so_arm.urdf"
export GO2_POLICY_PATH="/path/to/exported/policy.pt"
export LEROBOT_PYTHON="/path/to/lerobot/bin/python"

/path/to/isaacsim/bin/python -u src/sim/go2_soarm.py \
  --enable_cameras --show_camera_viewport --leader_auto \
  --leader_port_dev /dev/ttyACM0 --leader_id teleop_leader_v1
```

`--leader_auto`가 브리지를 직접 실행하므로 별도 브리지를 함께 실행하지 마세요. 자동 실행 로그는 기본적으로 `/tmp/soarm_leader_teleop.log`에 저장됩니다.

## 브리지만 확인하기

`soarm_nbv/start_teleop.sh`는 리더 암 데이터를 ZMQ로 전송합니다. 이 명령은 Isaac Sim을 시작하지 않습니다. 포트 및 인자 목록은 다음과 같이 확인합니다.

```bash
bash soarm_nbv/start_teleop.sh --help
```

## 실행 전후 확인

자동 모드에서는 기존에 같은 리더 스크립트로 실행한 프로세스를 정리합니다. 다른 실험이 같은 브리지를 사용 중인지 먼저 확인하세요. 손목 카메라는 그리퍼 링크 아래에 고정되어 팔과 함께 움직입니다.

```bash
python3 -m py_compile \
  src/sim/go2_soarm.py \
  soarm_nbv/leader_teleop_bridge.py \
  soarm_nbv/zmq_bridge.py \
  soarm_nbv/safety.py

bash -n soarm_nbv/start_teleop.sh
```

실행 로그에서 아래 메시지를 확인합니다.

```text
Leader Teleoperation: ENABLED
Leader Action Apply: ENABLED
RL Locomotion Policy: ENABLED
leader action applied deg
SO-Arm current deg
SO-Arm target-current deg err
```
