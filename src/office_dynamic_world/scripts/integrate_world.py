
import argparse
import copy
import xml.etree.ElementTree as ET
from pathlib import Path


# ==========================================
# 1. 경로 설정
# ==========================================

BASE_DIR = Path(__file__).resolve().parents[1]

STATIC_FILE = BASE_DIR / "integration" / "static_office.sdf"
DYNAMIC_DIR = BASE_DIR / "worlds"
OUTPUT_DIR = BASE_DIR / "integration"


# ==========================================
# 2. SDF 파일 읽기
# ==========================================

def load_world(file_path):

    if not file_path.exists():
        raise FileNotFoundError(
            f"파일을 찾을 수 없습니다: {file_path}"
        )

    tree = ET.parse(file_path)
    root = tree.getroot()

    world = root.find("world")

    if world is None:
        raise ValueError(
            f"world 요소가 없습니다: {file_path}"
        )

    return tree, world


# ==========================================
# 3. 동적 객체 추출
# ==========================================

def extract_dynamic_objects(dynamic_world):

    objects = []

    # 이동하는 Actor
    for actor in dynamic_world.findall("actor"):

        objects.append(copy.deepcopy(actor))

    # 정지 상태의 사람 Model
    for model in dynamic_world.findall("model"):

        name = model.get("name", "")

        if name.startswith("person_"):

            objects.append(copy.deepcopy(model))

    return objects


# ==========================================
# 4. 중복 이름 검사
# ==========================================

def check_duplicate_names(static_world, dynamic_objects):

    existing_names = set()

    for element in static_world.findall("model"):
        existing_names.add(element.get("name"))

    for element in static_world.findall("actor"):
        existing_names.add(element.get("name"))

    for obj in dynamic_objects:

        name = obj.get("name")

        if name in existing_names:

            raise ValueError(
                f"객체 이름이 중복됩니다: {name}"
            )

        existing_names.add(name)


# ==========================================
# 5. 동적 객체 통합
# ==========================================

def integrate_world(scenario):

    print("\n==============================")
    print(f"{scenario} 월드 통합 시작")
    print("==============================")

    # 정적 월드 읽기
    static_tree, static_world = load_world(STATIC_FILE)

    # 동적 월드 읽기
    dynamic_file = (
        DYNAMIC_DIR /
        f"{scenario.lower()}.sdf"
    )

    _, dynamic_world = load_world(dynamic_file)

    # 동적 객체 추출
    dynamic_objects = extract_dynamic_objects(
        dynamic_world
    )

    if not dynamic_objects:

        raise ValueError(
            "통합할 동적 객체가 없습니다."
        )

    print(
        f"추출된 동적 객체: {len(dynamic_objects)}개"
    )

    # 이름 중복 검사
    check_duplicate_names(
        static_world,
        dynamic_objects
    )

    # 정적 월드에 동적 객체 추가
    for obj in dynamic_objects:

        static_world.append(obj)

        print(
            f"객체 추가 완료: "
            f"{obj.get('name')}"
        )

    # 최종 SDF 저장
    output_file = (
        OUTPUT_DIR /
        f"office_integrated_{scenario.lower()}.sdf"
    )

    ET.indent(
        static_tree,
        space="  "
    )

    static_tree.write(
        output_file,
        encoding="utf-8",
        xml_declaration=True
    )

    print("\n==============================")
    print("월드 통합 완료!")
    print(f"저장 위치: {output_file}")
    print("==============================")


# ==========================================
# 6. 메인 함수
# ==========================================

def main():

    parser = argparse.ArgumentParser(
        description="Static + Dynamic World Integration"
    )

    parser.add_argument(
        "--scenario",
        required=True,
        choices=["O1", "O2", "O3"]
    )

    args = parser.parse_args()

    integrate_world(args.scenario)


if __name__ == "__main__":

    main()
