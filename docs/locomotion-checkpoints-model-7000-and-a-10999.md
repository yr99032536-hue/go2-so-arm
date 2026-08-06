# Go2 + Reversed SO101 보행 체크포인트 기록

기록일: 2026-08-06

이 문서는 `model_7000.pt`와 `Model A 10999`를 서로 다른 용도의 기준점으로 구분한다.

- **Model 7000**: 평지 보행에 사용하는 검증 기준점
- **Model A 10999**: 전진 방향은 복구했지만 정지 안정성에 실패한 비교용 체크포인트

체크포인트 바이너리는 이 저장소에 포함하지 않는다. 아래 SHA-256을 모델 식별의 기준으로 사용한다.

## 1. 공통 로봇 및 정책 구조

| 항목 | 값 |
|---|---|
| 로봇 | Unitree Go2 + reversed SO101 7DOF arm |
| 팔 좌표계 | reversed `elbow_flex`: 0°=접힘, 180°=펼침 |
| 정책 관측 | 48차원 |
| 정책 출력 | 다리 12개 관절 action |
| Actor | MLP `[48, 512, 256, 128, 12]` |
| Critic hidden layers | `[512, 256, 128]` |
| Activation | ELU |
| 제어 주기 | 50 Hz |

두 체크포인트 모두 현재 파일을 다시 읽어 actor tensor가 유한값이며 동일한 48→12 네트워크 구조임을 확인했다.

## 2. Model 7000 — 평지 보행 기준점

### 2.1 식별 정보

| 항목 | 값 |
|---|---|
| 라벨 | `Model 7000` |
| 파일명 | `model_7000.pt` |
| 체크포인트 iteration | 7000 |
| 파일 크기 | 4,584,437 bytes |
| SHA-256 | `4b9546774031b6da739bccf957a4324737c0d1d07aac15016e76159be8f8a96c` |
| 학습 태스크 | `Isaac-Velocity-Flat-Unitree-Go2-SO101-7Motor-Reversed-v0` |
| 지형 | Flat plane |
| 역할 | 배포 및 후속 warm-start의 검증 기준점 |

원본 워크스테이션 경로:

```text
/home/iy/Isaac/IsaacLab/logs/rsl_rl/unitree_go2_so101_7motor_reversed_flat/2026-07-26_07-04-08/model_7000.pt
```

### 2.2 학습 조건

| 항목 | 값 |
|---|---|
| 학습 방식 | scratch PPO |
| 전체 실행 예산 | 8,000 iterations |
| 선택 지점 | iteration 7,000 |
| 병렬 환경 | 1,024 |
| Rollout | 24 steps/env/iteration |
| 저장 주기 | 500 iterations |
| Seed | 42 |
| PPO 구현 | `DiagnosticPPO` |
| Learning rate | `5e-4` |
| Schedule | adaptive |
| Initial action noise std | `0.8` |
| Gamma / lambda | `0.99` / `0.95` |
| Gradient norm limit | `0.5` |
| Desired KL | `0.02` |

속도 명령 범위는 `lin_vel_x`, `lin_vel_y`, `ang_vel_z` 각각 `[-1.0, 1.0]`이었다. 주요 보상은 선속도 추종 `1.5`, yaw 추종 `0.75`, 수직속도 `-2.0`, action rate `-0.01`, undesired contact `-2.0`, 평면 자세 `-1.0`, 관절 한계 `-10.0`, base height `-5.0`이었다.

### 2.3 선택 근거와 검증

TensorBoard에서 체크포인트 중심 ±25-step window를 같은 규칙으로 비교한 기록은 다음과 같다.

| 지표 | Model 7000 |
|---|---:|
| 평균 reward | 34.9353 (`n=38`) |
| 해당 시점 학습 로그 reward | 34.4170 |
| Episode length | 981.32 |
| Action std | 0.5390 |
| Action-rate penalty | -0.0935 |
| KL | 0.02965 |

터미널 `model_8000.pt`의 같은 기준 평균 reward는 34.2018이어서, 단순히 마지막 iteration이 아니라 지표와 재생 결과가 더 나은 Model 7000을 선택했다.

네이티브 재생 영수증:

- 실행 종료 코드: `0`
- 영상: 299 frames, 1280×720, 50 FPS, 5.98 s
- 영상 SHA-256: `b2af7b66d8eb09f5e44843b2cc96ab2e2210e9c6f3d44f103541204728ed9a4d`
- 배포 관측: W 명령에서 `vel_b_x=+0.78 m/s`, 세계 X축 `+0.98 m`; S 명령에서 `vel_b_x=-0.65 m/s`; A/D 횡이동 확인

**판정:** Model 7000은 평지 보행의 승인 기준점이다. standing/walking 혼합 학습이나 험지 학습의 결과로 취급하지 않는다.

## 3. Model A 10999 — 혼합학습 실패 기준선

### 3.1 식별 정보

| 항목 | 값 |
|---|---|
| 라벨 | `Model A 10999` |
| 파일명 | `model_A_10999.pt` |
| Architecture | A |
| 체크포인트 iteration | 10999 |
| Model 7000 이후 추가 업데이트 | 4,000 |
| 파일 크기 | 4,585,127 bytes |
| SHA-256 | `d73606045b1fc650b267d25f5cef4e05ae18ee6e44ca550b8ae53e79563e340b` |
| TorchScript SHA-256 | `23ceb0e880bc0eee7acccbf7e7adb4c9293701427a0f52a2e8dffc7575df3e08` |
| 상태 | `FAILED_STANDING_STABILITY` |
| 용도 | 실패 회귀시험 및 보상 개선 전후 비교 전용 |

보존된 워크스테이션 경로:

```text
/home/iy/Isaac/IsaacLab/logs/rsl_rl/unitree_go2_so101_7motor_mixed_direction_recovery_4000/phase1_posealigned500_20260805_175150/failed_checkpoints/2026-08-06_model_10999_standing_jitter/
```

### 3.2 Warm-start 및 2-phase 조건

- 검증된 Model 7000의 SHA-256을 확인한 뒤 actor/critic을 warm-start했다.
- 이전 optimizer momentum은 버리고 fresh optimizer를 사용했다.
- Learning rate: fixed `1e-4`
- Initial action noise std: `0.3`
- 총 4,000 mixed PPO updates
  - Phase 1: local updates 0–499, iterations 7000–7499
  - Phase 2: local updates 500–3999, iterations 7500–10999
- Episode-static 할당: standing 40% / walking 60%, 매 5개 환경에서 2/3 quota
- 선속도 추종 보상: `track_lin_vel_xy_exp=5.0`
- 전진 명령 중 후진 속도 패널티: `forward_command_backward_velocity=-5.0`
- Checkpoint cursor: `mixedUpdatesCompleted=4000`, `nextLocalI=4000`

### 3.3 성공한 부분: 전진 방향 복구

초기 terminal QA는 `cmd=[+0.8, 0, 0]`의 500-step 전진 시험을 통과했다.

- `vel_b_x`: step 100 `+0.7543`, step 200 `+0.6849`, step 300 `+0.6933 m/s`
- 500-step 순 X 변위: `+1.164 m`
- step 300 root height: `0.397 m`
- 비유한 값과 전도 없음

후속 재생에서도 W 전진 명령이 양의 body-frame X 속도를 만들었다. 따라서 이 모델의 최종 실패 원인은 WASD 부호 반전이나 정책 파일 오배포가 아니다.

### 3.4 최종 실패: zero-command 정지 불안정

초기 QA는 전진만 확인했기 때문에 불완전했다. 정확한 mixed 학습 환경과 원래 `go2_soarm.py` 배포 환경에서 `command=[0,0,0]`을 별도로 시험하자 다음 실패가 재현됐다.

#### Mixed 학습 환경, zero command 500 steps

| 지표 | 결과 |
|---|---:|
| 누적 XY 변위 | `[+0.7203, +0.0802] m` |
| 최종 `vel_b_x` | `-0.0521 m/s` |
| 최대 절대 action | `9.5557` |
| Reset | 없음 |

#### 원래 배포 환경, zero command 500 physics steps

| 지표 | 결과 |
|---|---:|
| X 변위 | `-0.259 m` |
| 관측 `vel_b_x` | `-0.1419 m/s` |
| 최대 절대 action | `8.2691` |
| 최종 root height | `0.391 m` |

2026-08-06 GUI 재현에서도 정지 명령 중 action maximum이 반복해서 약 `5.7–9.4`까지 올라가고 후진 드리프트가 약 `-0.02–-0.15 m/s` 범위로 반복됐다. 잠깐 몸체 속도가 줄어도 관절에 큰 진동성 명령이 남아 사용자가 관측한 “제자리에서 다각거림”이 지속됐다.

**최종 판정:** 전진 방향은 복구됐지만 standing 안정성이 실패했다. 이는 키 매핑이나 배포 경로 문제가 아니라 혼합 정책 학습 결과의 결함이다. Model A 10999는 성공 모델로 배포하지 않는다.

## 4. 두 체크포인트 비교

| 구분 | Model 7000 | Model A 10999 |
|---|---|---|
| 학습 지형/목표 | 평지 walking | 평지 standing 40% + walking 60% |
| 시작 방식 | scratch PPO | Model 7000 warm-start |
| Iteration | 7000 | 10999 |
| 전진 명령 | 정상 | 방향은 정상 |
| 정지 안정성 | 혼합 standing 정책 대상 아님 | 실패: jitter, drift, 과도한 action |
| 사용 상태 | 평지 배포 기준점 | 실패 비교 기준선 |
| SHA-256 | `4b954677...a96c` | `d7360604...40b` |

## 5. 재현 명령

워크스테이션에서 보존된 TorchScript를 원래 시뮬레이션에 적용한 명령이다.

```bash
cd /home/iy/Isaac/Robotics/robot_models
/home/iy/miniconda3/envs/isaacsim-5.1/bin/python src/sim/go2_soarm.py \
  --go2_policy_path /home/iy/Isaac/IsaacLab/logs/rsl_rl/unitree_go2_so101_7motor_mixed_direction_recovery_4000/phase1_posealigned500_20260805_175150/failed_checkpoints/2026-08-06_model_10999_standing_jitter/policy.pt \
  --go2_policy_obs_mode flat \
  --robot_model so101_7motor_reversed
```

조작 키는 W/S 전진·후진, A/D 횡이동, Q/E yaw, K 정지다.

## 6. 보존 원칙

1. Model 7000은 평지 보행과 후속 warm-start의 immutable 기준점으로 취급한다.
2. Model A 10999는 이름과 실패 영수증을 유지하고 성공 모델로 덮어쓰지 않는다.
3. 모델을 복사하거나 내보낼 때 반드시 SHA-256을 다시 확인한다.
4. 보행 QA에는 전진뿐 아니라 후진, 횡이동, yaw, zero-command 장기 정지를 모두 포함한다.
5. 정지 검증은 몸체 변위·속도뿐 아니라 raw action maximum과 관절 떨림도 함께 판정한다.
