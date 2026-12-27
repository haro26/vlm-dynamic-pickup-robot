
#!/bin/bash

set -e

# 프로젝트 경로
BASE_DIR="$(cd "$(dirname "$0")/.." && pwd)"

# 시나리오 입력 확인
if [ -z "$1" ]; then
    echo "사용법: ./run_scenario.sh O1"
    exit 1
fi

SCENARIO=$(echo "$1" | tr '[:lower:]' '[:upper:]')

# 시나리오 이름 통일
case "$SCENARIO" in
    1|01|O1)
        SCENARIO="O1"
        ;;
    2|02|O2)
        SCENARIO="O2"
        ;;
    3|03|O3)
        SCENARIO="O3"
        ;;
    *)
        echo "잘못된 시나리오입니다."
        echo "O1, O2, O3 중 선택하세요."
        exit 1
        ;;
esac

echo "=============================="
echo "$SCENARIO 시나리오 실행"
echo "=============================="

# SDF 자동 생성
python3 "$BASE_DIR/scripts/generate_actors.py" \
    --scenario "$SCENARIO"

# SDF 경로
SDF_FILE="$BASE_DIR/worlds/$(echo "$SCENARIO" | tr '[:upper:]' '[:lower:]').sdf"

# 파일 확인
if [ ! -f "$SDF_FILE" ]; then
    echo "SDF 파일을 찾을 수 없습니다."
    exit 1
fi

echo "Gazebo 실행: $SDF_FILE"

# Gazebo 실행
gz sim "$SDF_FILE"
