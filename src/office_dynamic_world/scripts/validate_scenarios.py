
import json
import xml.etree.ElementTree as ET
from pathlib import Path


BASE_DIR = Path(__file__).resolve().parents[1]

CONFIG_FILE = BASE_DIR / "config" / "pedestrians.json"
WORLD_DIR = BASE_DIR / "worlds"

SCENARIOS = ["O1", "O2", "O3"]


def load_config():

    with open(CONFIG_FILE, "r", encoding="utf-8") as file:
        return json.load(file)


def validate_sdf(scenario, people):

    sdf_file = WORLD_DIR / f"{scenario.lower()}.sdf"

    print(f"\n===== {scenario} SDF 검사 =====")

    # 파일 존재 여부
    if not sdf_file.exists():
        print("[FAIL] SDF 파일이 없습니다.")
        return False

    print("[PASS] SDF 파일 존재")

    # XML 검사
    try:
        tree = ET.parse(sdf_file)
        root = tree.getroot()

    except ET.ParseError as error:
        print(f"[FAIL] XML 오류: {error}")
        return False

    print("[PASS] XML 구조 정상")

    world = root.find("world")

    if world is None:
        print("[FAIL] world 요소가 없습니다.")
        return False

    print("[PASS] world 요소 확인")

    # 생성 객체 확인
    actors = world.findall("actor")

    models = world.findall("model")

    person_models = [
        model for model in models
        if model.get("name", "").startswith("person_")
    ]

    expected_count = len(people)

    if scenario in ["O1", "O2"]:

        if len(actors) != expected_count:
            print("[FAIL] Actor 개수 불일치")
            return False

        print(f"[PASS] Actor 개수: {len(actors)}")

        # 각 Actor 검사
        for actor in actors:

            name = actor.get("name")

            config = next(
                (p for p in people if p["id"] == name),
                None
            )

            if config is None:
                print(f"[FAIL] 설정에 없는 Actor: {name}")
                return False

            trajectory = actor.find(
                "./script/trajectory"
            )

            if trajectory is None:
                print(f"[FAIL] {name}: trajectory 없음")
                return False

            waypoints = trajectory.findall("waypoint")

            if len(waypoints) < 2:
                print(f"[FAIL] {name}: waypoint 부족")
                return False

            print(
                f"[PASS] {name}: "
                f"경유점 {len(waypoints)}개"
            )

            delay = actor.findtext(
                "./script/delay_start"
            )

            if delay is None:
                print(f"[FAIL] {name}: delay_start 없음")
                return False

            print(
                f"[PASS] {name}: "
                f"시작 지연 {delay}초"
            )

    elif scenario == "O3":

        if len(person_models) != expected_count:
            print("[FAIL] 대화 인물 개수 불일치")
            return False

        print(
            f"[PASS] 정지 인물 개수: "
            f"{len(person_models)}"
        )

        for model in person_models:

            if model.find("link") is None:
                print(
                    f"[FAIL] {model.get('name')}: "
                    "몸체 링크 없음"
                )
                return False

            print(
                f"[PASS] {model.get('name')}: "
                "모델 구조 확인"
            )

    print(f"\n{scenario} SDF 검사 완료!")

    return True


def main():

    print("================================")
    print("동적 월드 SDF 자동 검증")
    print("================================")

    data = load_config()

    pedestrians = data["pedestrians"]

    results = {}

    for scenario in SCENARIOS:

        people = [
            person
            for person in pedestrians
            if person["scenario"] == scenario
        ]

        if not people:
            print(f"[FAIL] {scenario}: 설정 객체 없음")
            results[scenario] = False
            continue

        results[scenario] = validate_sdf(
            scenario,
            people
        )

    print("\n================================")
    print("최종 검증 결과")
    print("================================")

    for scenario, result in results.items():

        status = "PASS" if result else "FAIL"

        print(f"{scenario}: {status}")

    if all(results.values()):

        print("\n전체 SDF 검증 성공!")

    else:

        print("\n일부 SDF 파일을 확인해야 합니다.")


if __name__ == "__main__":

    main()
