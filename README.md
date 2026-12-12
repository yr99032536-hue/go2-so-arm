# Go2 SO-Arm Leader Teleoperation

Isaac Sim에서 Go2 보행 정책을 유지하면서 실제 SO-Arm 리더 암의 관절 목표를 시뮬레이션 SO-Arm에 적용하기 위한 초기 프로젝트 스냅샷입니다.

## 포함 파일

- `src/sim/go2_soarm.py`: Go2 + SO-Arm Isaac Sim 실행 스크립트
- `soarm_nbv/leader_teleop_bridge.py`: 실제 리더 암을 읽어 ZMQ action으로 보내는 브리지
- `soarm_nbv/zmq_bridge.py`: ZMQ 송수신 유틸리티
- `soarm_nbv/safety.py`: 관절 제한 및 단위 변환 유틸리티
- `soarm_nbv/start_teleop.sh`: 리더 암 텔레오퍼레이션 실행 스크립트
- `docs/teleoperation-notes.md`: 적용 내용과 원인 분석 기록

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

## 핵심 변경

- `--leader_auto` 실행 시 리더 암 action 적용을 자동 활성화합니다.
- 리더 암 브리지를 GR00T 브리지와 분리해서 별도 `ActionSubscriber`로 받습니다.
- 매 시뮬레이션 step마다 최신 리더 암 목표를 SO-Arm 관절 target에 즉시 반영합니다.
- RL 보행 정책이 leg target을 갱신한 뒤에도 arm target을 다시 덮어써서 팔 명령이 사라지지 않게 했습니다.
- 예전 브리지 프로세스가 남아 있으면 같은 ZMQ port를 잡아 텔레오퍼레이션이 먹히지 않으므로, 실행 전 stale leader bridge를 정리합니다.
- 손목 카메라는 SO-Arm mimic 데이터셋 생성 스크립트의 방식에 맞춰 gripper link 하위에 고정하고 wrist camera offset/config를 조정했습니다.

## 빠른 검증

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
