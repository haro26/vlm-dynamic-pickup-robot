#!/usr/bin/env bash
# 시험 월드로 시뮬을 켠다. 추가 launch 인자는 그대로 전달된다.
#   scripts/run_sim.sh                           # 헤드리스
#   scripts/run_sim.sh gz_headless_mode:=False   # Gazebo 창 표시
HERE="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
WORLD="$HERE/test_worlds/perception_test.sdf"
if [ -n "$MUG" ]; then      # MUG=white 또는 kristen: 머그만 바꾼 월드를 /tmp에 만든다
  mkdir -p /tmp/vdp_eval
  python3 "$HERE/scripts/make_mug_world.py" "$WORLD" "$MUG" "/tmp/vdp_eval/world_$MUG.sdf" || exit 1
  WORLD="/tmp/vdp_eval/world_$MUG.sdf"
fi
exec ros2 launch rosbot_gazebo simulation.yaml robot_model:=rosbot_xl \
  configuration:=manipulation_pro gz_headless_mode:=True rviz:=False \
  gz_world:="$WORLD" "$@"
