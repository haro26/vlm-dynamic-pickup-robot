# vlm-dynamic-pickup-robot

VLM 기반 동적 환경 이해 및 안전한 물체 수거 로봇
ROS 2 Jazzy · Gazebo Harmonic · Husarion ROSbot XL + OpenMANIPULATOR-X (시뮬레이션)

## 개요

- **목표**: 사무실 실내에서 사람과 파티션을 피하면서 목표 물체를 찾아가 집어 오는 로봇
- **구조**: 빠른 반응(갑자기 끼어든 사람 피하기)은 YOLO · 추적 · Nav2가, 큰 판단("저 사람이 이쪽으로 오니까 기다려")은 VLM이 몇 초에 한 번씩 맡는다
- **일정**: 1/23 중간발표 · 1/30 기능 동결 · 2/6 최종발표

## 팀

| 파트 | 담당 | 하는 일 |
|---|---|---|
| A 인식 | 수혁 / 동현 (12/27 확정) | 센서, YOLO 탐지, 추적(MOT), depth로 3D 위치 |
| B 판단 | 민경 | VLM, 행동 결정 노드, 작업 순서 상태 머신 |
| C 내비 · 시나리오 | 원진 | SLAM, Nav2, 동적 장애물 회피, 사람 · 파티션 시나리오 |
| D 팔 · 월드 | 수혁 / 동현 (12/27 확정) | MoveIt 2, 집기, 정적 사무실 월드 |
| 통합 리드 | 수혁 | 인터페이스 문서, 공용 메시지, main 관리, 통합 테스트 |

## 폴더 구조

```
vlm-dynamic-pickup-robot/
├── vdp_worlds/        # 사무실 월드 (models/: 정적 배치, worlds/: 시나리오, launch/)
├── vdp_bringup/       # 전체 실행 launch, 맵, RViz 설정
├── vdp_navigation/    # Nav2 설정 (C)
├── vdp_perception/    # YOLO · 추적 · 3D 위치 (A)
├── vdp_decision/      # VLM · 행동 결정 · 상태 머신 (B)
├── vdp_manipulation/  # MoveIt 2 · 집기 (D)
├── vdp_interfaces/    # 공용 메시지 (2주차에 생성, 통합 리드)
├── docs/              # 인터페이스 문서 등
├── team.repos         # 외부 레포(rosbot_ros 등) 고정 버전
└── setup.sh           # 설치 스크립트
```

패키지 이름 앞의 `vdp_`는 ROS 기본 패키지(`perception` 등)와 이름이 겹치지 않게 붙인 것.

## 패키지가 하는 일

| 패키지 | 비유 | 하는 일 | 담당 |
|---|---|---|---|
| `vdp_worlds` | 무대 | Gazebo 사무실 월드, 사람 · 파티션 시나리오 | 정적: 민경 → D, 동적: 원진 |
| `vdp_perception` | 눈 | 카메라로 사람 · 컵을 찾고 3D 위치 · 움직임 추적 | A |
| `vdp_decision` | 머리 | 상황을 보고 "기다려 / 돌아가 / 집어" 결정 (VLM) | B |
| `vdp_navigation` | 다리 | 장애물을 피해 목적지까지 이동 (Nav2) | C |
| `vdp_manipulation` | 손 | 팔로 컵 집기 (MoveIt 2) | D |
| `vdp_bringup` | 실행 버튼 | 전체를 한 번에 켜는 launch, 맵, RViz 설정 | 통합 리드 |

패키지끼리 주고받는 메시지 4개(추적 물체 목록 · 상황 판단 결과 · 행동 명령 · 작업 상태)는 `docs/interfaces.md`에 정리한다.

~~~
vdp_worlds (시뮬) ─ 카메라·라이다 ─▶ vdp_perception ─ 추적 물체 목록 ─▶ vdp_decision
vdp_decision ─ 행동 명령 ─▶ vdp_navigation / vdp_manipulation
vdp_navigation / vdp_manipulation ─ 작업 상태 ─▶ vdp_decision
~~~

## 설치 (처음 한 번)

준비: Ubuntu 24.04 + ROS 2 Jazzy desktop

```bash
mkdir -p ~/rosbot_ws/src && cd ~/rosbot_ws/src
git clone https://github.com/haro26/vlm-dynamic-pickup-robot.git
cd vlm-dynamic-pickup-robot
bash setup.sh
```

중간에 sudo 비밀번호를 물어보면 입력하면 된다.

## 실행

새 터미널에서:

```bash
# 팔 달린 ROSbot XL 시뮬
ros2 launch rosbot_gazebo simulation.yaml robot_model:=rosbot_xl configuration:=manipulation

# (다른 터미널) MoveIt으로 팔 움직이기
ros2 launch rosbot_moveit rviz.launch.py
```

- 노트북이 느리면 첫 명령 끝에 `gz_headless_mode:=True` (Gazebo 화면 없이 실행, RViz로만 보기)
- `robot_model:=rosbot_xl`을 빼먹으면 팔 없는 작은 ROSbot이 뜬다

---

# 팀 규칙

4명이 한 레포에서 서로 안 꼬이게 하기 위한 약속.

## 1. 브랜치

- `main`은 **항상 빌드되고 시뮬이 뜨는 상태**로 유지한다. **main에 직접 push 금지.**
- 작업은 브랜치를 따서 한다: `주제/작업`
  - 1주차: `world/static-office`, `world/dynamic-actors`, `robot/bringup`
  - 2주차부터: `a/yolo-detect`, `b/decision-node`, `c/nav2-costmap`, `d/grasp`, `int/interfaces`
- 작업 시작 전에는 항상 최신 main에서 브랜치를 딴다.
  ```bash
  git checkout main && git pull
  git checkout -b world/static-office
  ```
- 브랜치는 오래 끌지 않는다. **2~3일 안에 PR 올리고 합치기.** 오래 끌수록 충돌이 커진다.

## 2. 커밋 메시지

`[태그] 한 줄 설명`

- 태그: `[A]` `[B]` `[C]` `[D]` `[통합]` `[월드]` `[로봇]` `[문서]`
- 예: `[월드] 선반 4개 배치`, `[C] costmap inflation 반경 조정`

## 3. Pull Request

PR 올리기 전에 확인:
1. `colcon build`가 에러 없이 된다
2. 시뮬을 띄워서 내 기능이 한 번은 돌아간다

PR 설명은 두 줄이면 충분하다:
- **뭘 바꿨는지**
- **어떻게 확인했는지**

1명이 확인(Approve)한 뒤 merge한다. 확인은 통합 리드(수혁)나 아무나.
합칠 때는 **Squash and merge**.

## 4. 폴더 주인

| 폴더 | 주인 |
|---|---|
| `vdp_worlds/models/` 정적 배치 | 1주 민경 → 2주부터 D |
| `vdp_worlds/worlds/`, `launch/` 사람 · 파티션 · 시나리오 | 원진 (C) |
| `vdp_bringup/` | 1주 수혁 · 동현 → 이후 통합 리드 |
| `vdp_navigation/` | C |
| `vdp_perception/` | A |
| `vdp_decision/` | B |
| `vdp_manipulation/` | D |
| `vdp_interfaces/`, `docs/`, `team.repos` | 통합 리드 |

- 남의 폴더를 고쳐야 하면 **먼저 단톡에 말한다.**
- **같은 파일을 둘이 동시에 고치지 않는다.** 정적 배치는 `models/office_layout/` 모델 하나로 만들고, 시나리오 월드(`worlds/office_s1.sdf` 등)는 그 모델을 불러온 뒤 사람 · 파티션만 얹는다.

## 5. 공용 메시지 (`vdp_interfaces`)

- 바꾸는 건 통합 리드만. 바꾸기 전에 단톡 공지 (전원 코드가 영향받는다).
- 토픽 이름 · 메시지 타입은 `docs/interfaces.md`에 적힌 것만 쓴다.

## 6. 절대 커밋 금지

이 레포는 **공개 레포**다. 올라간 건 누구나 볼 수 있다.

- **API 키 · 비밀번호** → `.env` 파일에 넣는다 (`.gitignore`가 막아줌)
- `build/` `install/` `log/`
- 큰 파일: rosbag, 큰 메쉬, 영상 → 팀 드라이브에 올리고 링크만 공유 (GitHub은 100MB 넘는 파일을 거부함)

## 7. 외부 레포 버전 (`team.repos`)

- `team.repos`에 고정된 버전만 쓴다. 다들 정확히 같은 버전을 받아야 "나는 되는데 너는 안 돼"가 안 생긴다.
- 버전을 올릴 때는 통합 리드가 `vcs export --exact`로 갱신하고 공지 → 전원 다시 받기:
  ```bash
  cd ~/rosbot_ws
  vcs import src < src/vlm-dynamic-pickup-robot/team.repos
  colcon build --symlink-install
  ```

## 8. 막혔을 때

- **30분 넘게 막히면** 혼자 붙잡지 말고 단톡에 공유한다.
- 할 일 시트에서 상태를 `막힘`으로 바꾼다.

