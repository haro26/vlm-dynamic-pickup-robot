# 추적 물체 메시지 초안 (통합 리드 검토용)

`vdp_interfaces`는 통합 리드만 만들 수 있어서 여기에 초안만 둔다. 확정되면
`vdp_perception/publishers.py`만 고치면 된다.

## vdp_interfaces/msg/TrackedObject.msg

```
int32 id                          # 같은 물체는 같은 번호. 3초 넘게 못 보면 새 번호가 된다
string class_name                 # "cup" 또는 "person"
float32 score                     # 마지막 검출 신뢰도 0~1. 시뮬 컵은 0.1~0.6으로 낮다
geometry_msgs/Point position      # 물체 중심 추정점 (m, header.frame_id 기준)
geometry_msgs/Vector3 velocity    # m/s, header.frame_id 기준
float32[9] position_covariance    # 3x3, m^2
geometry_msgs/Vector3 size        # 박스에서 추정한 대략적 크기 (m)
float32 time_since_seen           # 마지막으로 실제로 본 뒤 지난 시간(초). 0보다 크면 예측 위치
```

## vdp_interfaces/msg/TrackedObjectArray.msg

```
std_msgs/Header header            # stamp = 영상이 찍힌 시각, frame_id = odom (SLAM 이후 map)
TrackedObject[] objects           # 아무것도 없어도 빈 배열로 계속 보낸다
```

## docs/interfaces.md에 넣을 줄

| 메시지 | 토픽 이름 | 타입 | 주기 | 보내는 쪽 → 받는 쪽 |
|---|---|---|---|---|
| 추적 물체 목록 | `/perception/tracked_objects` | `vdp_interfaces/msg/TrackedObjectArray` | 약 7~8Hz (최소 3Hz) | A → B, C, D |

## 받는 쪽이 알아야 할 점

- 위치는 표면이 아니라 **중심 추정점**이다. 사람의 `z`는 박스가 화면 위에서 잘리면 틀리므로 `x, y`만 쓴다.
- 사람이 걷기 시작하면 속도가 실제 값을 따라잡는 데 약 1초 걸린다.
- `time_since_seen > 0`이면 방금 놓친 물체의 예측 위치다(최대 0.5초). 집기에는 쓰지 말 것.
- 메시지가 1초 넘게 안 오면 인식이 멈춘 것으로 본다.

## 지금 쓰는 임시 출력

- `/perception/tracked_objects` (`vision_msgs/Detection3DArray`): 표준 메시지라 속도가 없다
- `/perception/tracked_objects_json` (`std_msgs/String`): 속도까지 포함한 JSON
