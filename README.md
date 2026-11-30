<h1 align="center">F1TENTH Collision Detection &amp; Recovery</h1>

<p align="center">
  ROS 2 기반 충돌 감지 · 후진 복구 · 자율주행 복귀 시스템
</p>

<p align="center">
  <img src="assets/recovery-demo.gif" alt="F1TENTH collision detection and reverse recovery demo" width="720">
</p>

## 프로젝트 개요

벽에 부딪혀 멈춘 F1TENTH 경주차가 사람의 도움 없이 후진하고 다시 주행할 수 있도록 만든 **3인 팀의 자율주행 수업 프로젝트**입니다. 평소에는 Pure Pursuit로 경로를 따라가고, 충돌을 감지하면 복구 모드로 전환합니다. 후진이 끝나고 위치 추정이 안정됐다는 신호를 받으면 정상 주행으로 돌아갑니다.

복구 모드에서는 LiDAR 거리로 조향 방향을 고르는 규칙 기반 로직이 후진 명령을 생성합니다.

## 먼저 확인할 자료

1. [전체 시연 영상](시연%20영상.mov) — 충돌 감지부터 후진·주행 복귀까지의 흐름
2. [내 코드: 충돌 감지 노드](src/collision_detector/src/collision_detector_node.cpp) — 센서 입력으로 충돌 이벤트 발행
3. [내 코드: 복구 상태 전이](src/state_machine/state_machine/transitions.py) · [신호 수신과 상태 발행](src/state_machine/state_machine/state_machine.py) — 충돌·후진 완료·위치 안정화 신호를 받아 주행 상태 결정
4. [팀 최종발표 자료](프로젝트%20최종발표.pptx) — 역할 분담과 전체 시스템 설명

## 내가 맡은 부분

| 담당 | 직접 구현한 내용 |
| --- | --- |
| 충돌 감지(C++·ROS 2) | `/scan`·`/imu/data`·`/odom`을 받아 전방 근접, 충격, 급정지를 각각 판단하고 `/collision_detected` 이벤트를 발행하는 노드 |
| 상태 전환(Python·ROS 2) | `/collision_detected`·`/tln/backward_done`·`/pf/stable`을 받아 `NORMAL`(Pure Pursuit 주행)과 `RECOVERY`(복구) 사이의 전이 조건을 구현 |

**팀원 담당:** 충돌 후 후진 제어, 위치 추정과 안정화 판단, Pure Pursuit·복구 노드의 실행 전환. 아래의 시스템 설명에는 이 팀원 구현도 함께 포함됩니다.

## Recovery Sequence

<table>
  <tr>
    <td width="33%" align="center"><img src="assets/state-1-collision.jpg" alt="Collision detected" width="100%"></td>
    <td width="33%" align="center"><img src="assets/state-2-reverse.jpg" alt="Reverse recovery" width="100%"></td>
    <td width="33%" align="center"><img src="assets/state-3-resume.jpg" alt="Return to normal driving" width="100%"></td>
  </tr>
  <tr>
    <td valign="top"><strong>1. 충돌 감지</strong><br>LiDAR·IMU·Odometry 조건으로 충돌 이벤트를 발생시키고 <code>RECOVERY</code>로 전환합니다.</td>
    <td valign="top"><strong>2. 후진 복구</strong><br>정지 후 LiDAR 관측에 따라 초기 조향 방향을 정하고 규칙 기반 후진을 수행합니다.</td>
    <td valign="top"><strong>3. 정상 복귀</strong><br>후진 완료와 Particle Filter 안정화 신호를 모두 확인한 뒤 <code>NORMAL</code>로 복귀합니다.</td>
  </tr>
</table>

## System Architecture

<p align="center">
  <img src="assets/recovery-pipeline.svg" alt="Collision detection and recovery pipeline" width="100%">
</p>

## Implementation

### 1. 충돌 징후 감지 — 내 구현

세 가지 센서 입력을 이용해 근접·충격·급정지 상황을 감지합니다.

| 입력 | 코드에 적용된 감지 조건 |
| --- | --- |
| LiDAR | 중앙 인덱스 ±5 범위에서 유효 거리가 0.3m 미만 |
| IMU | 가속도 성분 절댓값의 합이 20.0 초과 |
| Odometry | 직전 절대 속도가 1.0 초과이고 현재 0.1 미만 |

조건을 만족하면 `/collision_detected` 토픽으로 이벤트를 전달합니다. 위 값은 구현 설정값이며 성능 측정 결과가 아닙니다.

관련 코드: [collision_detector_node.cpp](src/collision_detector/src/collision_detector_node.cpp)

### 2. 상태 전환 — 내 구현

정상 주행과 복구 동작을 `NORMAL`, `RECOVERY` 상태로 구분합니다.

```text
NORMAL
 └─ 충돌 감지 → RECOVERY

RECOVERY
 ├─ 후진 미완료 → 복구 상태 유지
 ├─ 후진 완료 + PF 불안정 → 복구 상태 유지
 └─ 후진 완료 + PF 안정 → NORMAL
```

후진 완료 신호만으로 정상 주행에 복귀하지 않고, Particle Filter의 안정화 신호를 함께 확인합니다. 복귀 시 관련 상태 플래그를 초기화합니다.

관련 코드:
- [transitions.py](src/state_machine/state_machine/transitions.py)
- [state_machine.py](src/state_machine/state_machine/state_machine.py)

### 3. 후진 복구 — 팀원 구현

충돌 처리 분기는 LiDAR 관측을 이용한 규칙 기반 제어로 구성되어 있습니다.

- 0.1초 정지 유지
- LiDAR 구간별 최소 거리로 초기 조향 방향 결정
- 시간에 따라 조향을 지수적으로 감쇠
- 속도 명령 `-0.5m/s`로 2초간 후진
- 후진 종료 시 정지 명령과 완료 이벤트 발행

같은 노드에 TinyLidarNet 추론 코드가 포함되어 있지만, **충돌 후 후진 분기는 규칙 기반으로 처리**합니다.

관련 코드: [inference_node.py](src/inference_node.py)

### 4. 제어기 전환과 위치 추정 — 팀원 구현

상태 머신에서 발행하는 `/state`를 구독해 Pure Pursuit와 복구 노드의 실행을 전환합니다.

Particle Filter는 후진 완료 이후 위치 추정의 안정화 조건을 평가하고, 정상 주행 복귀 판단에 사용할 신호를 전달합니다.

관련 코드:
- [controller_switcher.py](src/controller_switcher/controller_switcher/controller_switcher.py)
- [particle_filter.py](src/particle_filter.py)

## ROS Interfaces

| 토픽 | 메시지 | 역할 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR 관측 |
| `/imu/data` | `sensor_msgs/Imu` | 가속도 관측 |
| `/odom` | `nav_msgs/Odometry` | 충돌 감지용 속도 관측 |
| `/collision_detected` | `std_msgs/Bool` | 충돌 이벤트 |
| `/tln/backward_done` | `std_msgs/Bool` | 후진 완료 |
| `/pf/stable` | `std_msgs/Bool` | 위치 추정 안정화 |
| `/state` | `std_msgs/String` | 정상·복구 상태 |
| `/drive` | `ackermann_msgs/AckermannDriveStamped` | 주행 명령 |

토픽 이름은 포함된 코드의 기본 설정 기준입니다.

## Tech Stack

- **Middleware:** ROS 2
- **Languages:** Python, C++
- **Control:** Pure Pursuit, 규칙 기반 후진 제어
- **Localization:** Particle Filter
- **Inference:** TensorFlow / Keras, TinyLidarNet
- **Simulation:** ForzaETH 기반 환경

## Repository Structure

```text
assets/
├── recovery-demo.gif        # 복구 시연 GIF
├── recovery-pipeline.svg    # 상태 전이 파이프라인
└── state-*.jpg              # 단계별 대표 프레임

src/
├── collision_detector/       # 충돌 감지
├── state_machine/            # 상태 관리
├── controller_switcher/      # 제어기 전환
├── inference_node.py         # 모델 추론 및 후진 복구
├── particle_filter.py        # 위치 추정 및 안정화 평가
├── base_classes.py          # 시뮬레이터 관련 코드
├── pp.cpp
├── pp.hpp
├── ofc_enabled_tln.launch.py
├── localize.yaml
└── sim.yaml
```

## Demo & Documentation

- [시연 영상](시연%20영상.mov)
- [프로젝트 실행 매뉴얼](프로젝트%20실행%20매뉴얼.pdf)
- [프로젝트 최종발표](프로젝트%20최종발표.pptx)
- [프로젝트 제안서](프로젝트%20제안서.pdf)

## Reproducibility

이 저장소는 기존 ForzaETH 기반 환경에 적용한 수정 파일과 관련 패키지를 포함합니다. 전체 실행 환경을 독립적으로 제공하는 형태는 아닙니다.

실행을 위해서는 다음 항목의 확인이 필요합니다.

- 기반 시스템의 버전과 ROS 2 배포판
- `ofc`, `controller_cpp`, `stack_master` 등 참조 패키지
- 모델 파일 `f2_f4_silverstone_7lap.keras`
- 맵·경로 데이터와 실행 설정
- 중복 포함된 패키지 중 실제 사용본과 파일 배치

## Evaluation & Limitations

현재 README에는 확인 가능한 정량 실험 결과를 포함하지 않았습니다. 복구 성공률, 복구 시간, 충돌 감지 오탐·미탐률은 별도 실험 기록을 통해 보완할 항목입니다.

고정 임계값과 LiDAR 인덱스, 시간 기반 후진을 사용하므로 센서 구성과 주행 환경 변화에 따른 추가 검증이 필요합니다.

## Acknowledgements

ForzaETH 기반 시스템과 Pure Pursuit, TinyLidarNet, Particle Filter 구성을 활용했습니다. 포함된 코드의 기존 저작권 및 라이선스 고지를 유지합니다.
