# vdp_perception 0~3단계 결과 보고서

2026-12-26, 브랜치 `a/perception-pipeline` (push 안 함)

## 1. 요약

기준이 있는 항목은 모두 통과했다. 단, **컵 검출 통과는 파란 머그에만 해당한다.** 다른 컵은 1m에서 90%에 못 미쳤다.

| 단계 | 항목 | 기준 | 실측 | 결과 |
|---|---|---|---|---|
| 0 | RGB / depth 주기 (실제 시간) | 각 5Hz 이상 | 28.8 / 29.0Hz | 통과 |
| 0 | odom → 카메라 TF | 오류 없음 | 오류 없음 | 통과 |
| 0 | 카메라 방향 | 정면 | 좌우 0.1도, 아래로 11.45도 | 통과 |
| 1 | 처리 주기 (시뮬 켠 상태) | 3Hz 이상 | 6.8~8.4Hz | 통과 |
| 1 | 컵 1m 검출률 | 90% 이상 | 파란 머그 93% (93/100) | 통과 |
| 1 | 사람 1~3m 검출률 | 90% 이상 | 100% (모델 3종, 180/180) | 통과 |
| 2 | 컵 1m 평균 오차 | 5cm 이내 | 2.8cm (최대 7.0cm) | 통과 |
| 2 | 사람 3m 평균 오차 | 20cm 이내 | 수평 5.3cm (최대 11.5cm) | 통과 |
| 3 | 로봇 회전 중 정지 물체 속도 | 0.1m/s 이하, ID 유지 | 최대 컵 0.03, 사람 0.08m/s, ID 유지 | 통과 (3/3회) |
| 3 | 사람 0.8m/s 이동 | 속도 25%, 방향 20도 이내 | 평균 2~9%, 0.6~1.6도 | 통과 (3/3회) |
| 3 | 약 1초 가림 뒤 ID | 같은 ID | 1.3~2.0초 가려져도 유지 | 통과 (3/3회) |
| 3 | 로봇 주행 중 사람 이동 | 없음 | 속도 11~16%, 방향 3~11도 | 기록 |

읽을 때 주의할 점:
- 이동 시험의 오차는 **출발 후 1초를 뺀 값**이다. 사람이 걷기 시작하면 추정 속도가 실제를 따라잡는 데 약 1초 걸린다.
- 신뢰도 임계값과 추적 파라미터는 이 시험 월드에서 조정했다. 최종 수치는 그 뒤에 새로 찍거나 새로 돌려서 얻었지만, 같은 월드다.
- 사람 모델은 다리가 움직이지 않고 미끄러지듯 이동한다.

## 2. 직접 확인하는 방법

처음 한 번, 가상환경 설치 (이 노트북에는 이미 있음):

```bash
mkdir -p ~/venvs && touch ~/venvs/COLCON_IGNORE
python3 -m venv --system-site-packages ~/venvs/vdp_perception
~/venvs/vdp_perception/bin/pip install 'numpy<2' torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/venvs/vdp_perception/bin/pip install -r ~/rosbot_ws/src/vlm-dynamic-pickup-robot/vdp_perception/requirements.txt
cd ~/rosbot_ws && colcon build --symlink-install --packages-select vdp_perception
```

**터미널 1: 시뮬**

```bash
cd ~/rosbot_ws/src/vlm-dynamic-pickup-robot/vdp_perception
scripts/run_sim.sh          # Gazebo 창을 보려면 뒤에 gz_headless_mode:=False
```

약 20초 뒤 `[home-18]: process has finished cleanly`가 나오면 준비된 것이다. 다른 노트북에서 처음 실행하면 메쉬를 받느라 컨트롤러가 시간 초과로 죽는다. 그때는 Ctrl+C로 끄고 다시 켠다.

**터미널 2: 인식**

```bash
ros2 launch vdp_perception perception.launch.py
```

`준비 완료`, `RGB와 depth 정렬 확인됨`이 나오고 10초마다 `8.0Hz` 같은 처리 주기가 찍힌다. 다른 노트북에서는 첫 실행 때 모델을 내려받고 변환한다.

**터미널 3: 결과 보기**

```bash
ros2 topic echo --once --full-length --field data /perception/tracked_objects_json std_msgs/msg/String
ros2 topic hz /perception/tracked_objects                # 약 7~8Hz
ros2 run rqt_image_view rqt_image_view /perception/debug_image
```

person은 `position`이 (3.0, 1.0, 1.0) 근처, cup은 (1.5, 0.0, 0.35) 근처, `speed`는 0에 가까워야 한다. rviz2에서는 Fixed Frame을 `odom`으로 두고 `/perception/markers`를 추가한다. (rqt 창과 rviz2 화면은 내가 직접 띄워 보지 않았다. `debug_image` 내용은 파일로 저장해 확인했다.)

**평가 다시 돌리기** (터미널 1, 2를 켜 둔 채 새 터미널에서)

```bash
cd ~/rosbot_ws/src/vlm-dynamic-pickup-robot/vdp_perception
python3 scripts/stage0_check.py --tag perception_test
python3 scripts/stage1_capture.py --models cup_blue --dist 1.0 --n 100 --seed 200 --out /tmp/vdp_eval/final_cup1m
~/venvs/vdp_perception/bin/python scripts/stage1_eval.py --images /tmp/vdp_eval/final_cup1m --tag _final_cup1m
python3 scripts/stage2_eval.py
python3 scripts/stage3_eval.py --test rotate       # walk, occlusion, drive
python3 -m pytest test
```

## 3. 단계별 결과

### 0단계: 센서

토픽 이름, 프레임 이름, 해상도, fx(448.13)는 예상값과 같았다. depth는 32FC1(m)이고 RGB와 내부 파라미터, 프레임이 같다(정렬됨). 0.3m보다 가깝거나 20m보다 먼 곳은 `inf`다.

| 토픽 | 실제 시간 주기 (RELIABLE) | BEST_EFFORT로 받을 때 |
|---|---|---|
| RGB | 28.8Hz | 18.4Hz |
| depth | 29.0Hz | 13.8Hz |
| /scan | 9.6Hz | - |

실시간 배율은 0.95~1.0이고, 인식 노드를 켠 상태에서도 1.0이었다. 그리퍼 손가락이 화면 아래 가운데를 가리지만 정면은 비어 있다.

![RGB](results/stage0/rgb_perception_test.jpg)
![depth](results/stage0/depth_perception_test.jpg)

**책상(0.75m) 위 컵이 보이는가.** 카메라 높이가 0.415m라 책상 상판을 아래에서 올려다본다. 컵이 보이는 비율:

| 컵까지 거리 | 책상 앞 모서리에서 7cm 안쪽 | 15cm | 30cm |
|---|---|---|---|
| 0.5m | 화면 밖 | 화면 밖 | 화면 밖 |
| 1.0m | 78% | 50% | 0% |
| 2.0m | 89% | 75% | 44% |

![책상](results/stage0/desk_view.jpg)

### 1단계: 탐지

기본값: yolo26n, 입력 1280, ONNX Runtime 4스레드, 신뢰도 컵 0.10 / 사람 0.30.

검출률 (거리마다 20장, 컵 1m만 100장. 오검출은 440장 중 2개):

| 물체 | 0.5m | 1.0m | 1.5m | 2.0m | 3.0m | 5.0m |
|---|---|---|---|---|---|---|
| 파란 머그 (1280) | 100% | **93%** | 90% | 95% | 20% | - |
| 파란 머그 (640) | 80% | 85% | 5% | 0% | 0% | - |
| 빨간 플라스틱 컵 (1280) | 100% | 50% | 20% | 0% | 0% | - |
| 사람 3종 (1280) | - | 100% | - | 100% | 100% | 100% |

흰 머그와 무늬 머그는 모델을 고를 때만 쟀다. 같은 설정으로 1m에서 각각 75%, 85%였다(20장씩).

처리 시간 (yolo26n, 한 장당 ms):

| | PyTorch | ONNX Runtime | OpenVINO |
|---|---|---|---|
| 640, 시뮬 끔 | 37 | 20 | 21 |
| 1280, 시뮬 끔 | 104 | 66 | 72 |
| 1280, 시뮬 켬 | - | 69 | 83 |

그 뒤 CPU를 양보하도록 스레드 공회전을 꺼서, 실제 노드에서는 한 장에 95~130ms가 걸린다.

처음에는 모든 컵이 거의 0%였다. 원인은 모델만이 아니라 월드에도 있었다. GoogleResearch 머그들이 서로의 텍스처를 뒤집어썼고, 조명이 로봇 반대쪽을 비추고 있었다. 아래 그림의 둘째, 셋째 줄이 잘못된 텍스처다.

![텍스처 충돌](results/stage1/cup_crops_attempt0_texture_bug.jpg)

컵과 사람이 없는 사무실 월드(`husarion_office`)에서 로봇을 589도 돌리며 189프레임을 본 결과 오검출은 0이었다.

![사무실](results/stage1/false_positives_office.jpg)

### 2단계: 3D 위치 (로봇 정지, 배치 5회씩)

내보내는 점은 표면이 아니라 물체 중심 추정점이고, 정답도 중심축을 기준으로 비교했다. 컵은 3D 오차, 사람은 수평 오차다.

| 물체 | 거리 | 평균 | 최대 |
|---|---|---|---|
| 컵 | 0.5m | 1.8cm | 2.5cm |
| 컵 | **1.0m** | **2.8cm** | 7.0cm |
| 컵 | 1.5m | 2.8cm | 10.1cm |
| 컵 | 2.0m | 1.7cm | 2.7cm |
| 사람 | 1.0m | 7.4cm | 14.9cm |
| 사람 | 2.0m | 5.3cm | 8.7cm |
| 사람 | **3.0m** | **5.3cm** | 11.5cm |
| 사람 | 5.0m | 5.8cm | 15.4cm |

- 사람의 높이(z)는 2m 이내에서 24~48cm 틀린다. 박스가 화면 위에서 잘리기 때문이다. x, y만 쓴다.
- 정지 상태의 odom 오차는 0.00cm라 위 값은 모두 인식 오차다. 주행 시험에서는 odom 오차가 최대 6.5cm였다.

### 3단계: 추적과 속도

| 시험 | 1회 | 2회 | 3회 |
|---|---|---|---|
| 회전: 컵 속도 최대 | 0.031 | 0.025 | 0.030 m/s |
| 회전: 사람 속도 최대 | 0.077 | 0.078 | 0.079 m/s |
| 이동: 속도 오차 / 방향 오차 (가로, 대각선, 다가오기) | 9.0% / 1.6도 | 4.3% / 1.3도 | 2.3% / 0.6도 |
| 가림: 안 보인 시간 | 1.3초 | 1.8초 | 2.0초 (모두 같은 ID) |
| 주행: 속도 / 방향 / 위치 오차 (직진, 좌회전, 우회전) | 11% / 2.8도 / 8cm | 16% / 4.2도 / 14cm | 14% / 10.7도 / 25cm |

![회전](results/stage3/rotate.png)
![이동](results/stage3/walk.png)
![가림](results/stage3/occlusion.png)
![주행](results/stage3/drive.png)
![디버그 이미지](results/stage3/debug_image.jpg)

같은 검출 기록으로 비교한 ID 유지 횟수:

| 시험 | ByteTrack (2D) | 3D 거리 기반 (채택) |
|---|---|---|
| 회전, 사람 | 0/3 | 3/3 |
| 회전, 컵 | 2/3 | 3/3 |
| 가림 | 0/3 | 3/3 |
| 이동 | 3/3 | 3/3 |
| 주행 | 3/3 | 3/3 |

사람이 한 명뿐인 장면이다. **여러 사람이 교차하는 경우는 단위 테스트로만 확인했다.**

## 4. 결정하거나 고칠 것 (중요한 순서)

1. **어떤 컵을 쓸지.** 파란 머그(`Cole_Hardware_Mug_Classic_Blue`)를 권한다. 다른 컵이거나 2m보다 멀리서 찾아야 하면 추가 학습이 필요하다(6번에 계획).
2. **컵을 어디에 둘지.** 0.75m 책상은 가까이 가면 컵이 화면에서 사라진다. 0.3m 안팎의 낮은 받침을 권한다. 책상이어야 하면 팔 자세를 바꿔 위를 보게 해야 한다.
3. **컵 신뢰도 0.10이 괜찮은지.** 팀 사무실 월드가 완성되면 `stage1_false_positives.py`로 다시 확인한다.
4. **사람 출발을 약 1초 늦게 따라가는 것이 괜찮은지.** 더 빨라야 하면 `accel_sigma.person`을 0.8로 올린다. 대신 정지한 사람의 속도가 더 흔들린다.
5. **Ultralytics 라이선스(AGPL-3.0).** 공개 레포이고 과제라 문제는 작아 보이지만, 팀이 알고 있어야 한다.
6. `package.xml`, `setup.py`의 라이선스 칸이 아직 TODO다.
7. **push하기 전에 커밋 작성자를 바꿀 것.** 이 노트북에 git 이름과 이메일이 없어 임시 작성자(`dsh <dsh@localhost>`)로 커밋했다. 공개 레포라 이메일을 임의로 넣지 않았다.
   ```bash
   git config user.name "이름" && git config user.email "GitHub에 등록한 이메일"
   git rebase main --exec 'git commit --amend --reset-author --no-edit'
   ```

## 5. 팀에 공유할 것

- **메시지 초안**: [interface_proposal.md](interface_proposal.md)
- **월드 담당**: GoogleResearch 모델을 한 월드에 두 개 이상 넣으면 텍스처가 섞인다. 책상 높이 문제는 위 표 참고.
- **카메라 영상을 받는 모두**: BEST_EFFORT(`qos_profile_sensor_data`)로 받으면 큰 영상이 많이 유실된다. RELIABLE로 받는다.
- **내비 담당**: 로봇이 돌 때 odom TF의 방위각이 실제보다 약 0.85도(약 25ms) 늦다. 인식에서는 불확실도를 키워 버텼지만, SLAM에도 영향이 있을 수 있다.
- **팔 담당**: 모든 결과는 팔이 Home일 때 값이다. 그리퍼가 화면 아래 가운데를 가린다.
- **CPU**: 시뮬과 인식만으로 8코어를 꽤 쓴다. Nav2나 VLM을 같이 돌리면 처리 주기가 떨어질 수 있다. 그때는 `threads`나 `max_rate`를 낮춘다.
- **외부 설정 변경**: 지금은 필요 없다. 주기가 모자라면 ZED의 30Hz를 15Hz로 낮추는 것이 첫 후보다.

## 6. 남은 문제와 추정 원인

- **먼 컵과 다른 컵의 검출률이 낮음.** 3m에서 컵은 너비 20~30픽셀이고, 시뮬 그림이 학습 사진과 다르다.
  추가 학습 계획: `stage1_capture.py`가 정답 박스를 함께 저장하므로, 컵 4종과 거리, 배경, 조명을 바꿔 2,000~3,000장을 찍고 COCO의 컵, 사람 사진과 섞어 yolo26n을 미세 조정한다. 지금 정답 박스는 실제보다 커서 depth로 다듬어야 한다. CPU로는 오래 걸리니 Colab 같은 GPU를 권한다. 검증 사진은 학습에 안 쓴 월드에서 찍는다.
- **우회전 주행의 방향 오차 10.7도.** TF 지연과, 사람이 화면 가장자리로 빠지며 박스가 잘린 영향으로 보인다. 나눠서 재지는 않았다.
- **컵 1.5m에서 최대 오차 10cm.** 박스가 순간적으로 받침까지 넓어진 것으로 추정하지만 확인하지 못했다.
- **CPU가 바쁠 때 프레임 유실.** 마지막 측정에서 66장 중 5장은 맞는 depth가 없어 버렸다.
- **라이다 융합 없음.** 범위 밖이라 `/scan`이 나오는 것만 확인했다.

## 7. 바뀐 파일과 커밋

모두 `vdp_perception/` 안이다.

- 노드와 계산: `vdp_perception/` (`detector_node`, `tracker_node`, `detectors`, `depth`, `geometry`, `kalman`, `tracker`, `publishers`, `venv_path`)
- 설정과 실행: `config/perception.yaml`, `launch/perception.launch.py`, `requirements.txt`, `setup.py`, `package.xml`
- 시험: `test_worlds/perception_test.sdf`, `scripts/`, `test/`
- 문서: `docs/`

커밋 목록은 `git log --oneline main..a/perception-pipeline`으로 본다. 단계별로 나눴지만 마지막에 한꺼번에 커밋했다.

쓴 모델의 출처: 머그는 GoogleResearch(CC-BY 4.0), 플라스틱 컵과 사람은 OpenRobotics(CC0 1.0), 모두 Gazebo Fuel. 월드 틀은 `husarion_gz_worlds`(Apache-2.0)의 `empty_with_plugins.sdf`다.
