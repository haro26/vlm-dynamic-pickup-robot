
import json
import math
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path


# ==========================================
# 1. 프로젝트 경로 및 기본 설정
# ==========================================

BASE_DIR = Path(__file__).resolve().parents[1]

CONFIG_FILE = BASE_DIR / "config" / "pedestrians.json"
OUTPUT_DIR = BASE_DIR / "worlds"

ACTOR_MESH = (
    "https://fuel.gazebosim.org/1.0/"
    "Mingfei/models/actor/tip/files/meshes/walk.dae"
)


# ==========================================
# 2. XML 요소 생성 함수
# ==========================================

def add_text(parent, tag, value):

    element = ET.SubElement(parent, tag)
    element.text = str(value)

    return element


# ==========================================
# 3. 이동하는 보행자 생성
# ==========================================

def create_actor(world, person):

    start = person["start"]

    # waypoints가 있으면 사용하고,
    # 없으면 기존 end 좌표 사용
    if "waypoints" in person:
        points = [start] + person["waypoints"]

    elif "end" in person:
        points = [start, person["end"]]

    else:
        raise ValueError(
            f"{person['id']}: waypoints 또는 end가 필요합니다."
        )

    speed = float(person["speed"])

    if speed <= 0:
        raise ValueError(
            f"{person['id']}: 이동 속도는 0보다 커야 합니다."
        )

    # 각 구간의 이동 시간 계산
    segment_times = []
    total_time = 0.0

    for i in range(len(points) - 1):

        dx = points[i + 1][0] - points[i][0]
        dy = points[i + 1][1] - points[i][1]

        distance = math.hypot(dx, dy)

        if distance <= 0:
            raise ValueError(
                f"{person['id']}: 동일한 위치의 경유점이 있습니다."
            )

        duration = distance / speed

        total_time += duration
        segment_times.append(total_time)

    # Actor 생성
    actor = ET.SubElement(
        world,
        "actor",
        {"name": person["id"]}
    )

    add_text(actor, "pose", "0 0 0 0 0 0")

    # 사람 외형
    skin = ET.SubElement(actor, "skin")

    add_text(skin, "filename", ACTOR_MESH)
    add_text(skin, "scale", "1.0")

    # 걷기 애니메이션
    animation = ET.SubElement(
        actor,
        "animation",
        {"name": "walk"}
    )

    add_text(animation, "filename", ACTOR_MESH)
    add_text(animation, "interpolate_x", "true")

    # 이동 제어
    script = ET.SubElement(actor, "script")

    add_text(script, "loop", "false")
    add_text(script, "delay_start", person.get("delay", 0.0))
    add_text(script, "auto_start", "true")

    trajectory = ET.SubElement(
        script,
        "trajectory",
        {
            "id": "0",
            "type": "walk"
        }
    )

    # 첫 번째 waypoint
    dx = points[1][0] - points[0][0]
    dy = points[1][1] - points[0][1]

    yaw = math.atan2(dy, dx)

    waypoint = ET.SubElement(trajectory, "waypoint")

    add_text(waypoint, "time", "0")

    add_text(
        waypoint,
        "pose",
        f"{points[0][0]} {points[0][1]} 1.0 0 0 {yaw}"
    )

    # 나머지 waypoint
    for i in range(1, len(points)):

        dx = points[i][0] - points[i - 1][0]
        dy = points[i][1] - points[i - 1][1]

        yaw = math.atan2(dy, dx)

        waypoint = ET.SubElement(
            trajectory,
            "waypoint"
        )

        add_text(
            waypoint,
            "time",
            round(segment_times[i - 1], 3)
        )

        add_text(
            waypoint,
            "pose",
            f"{points[i][0]} {points[i][1]} 1.0 0 0 {yaw}"
        )

    print(f"\nActor: {person['id']}")
    print(f"시나리오: {person['scenario']}")
    print(f"경유점 개수: {len(points)}")
    print(f"시작 위치: {points[0]}")
    print(f"도착 위치: {points[-1]}")
    print(f"속도: {speed} m/s")
    print(f"전체 이동 시간: {total_time:.2f}초")
    print(f"시작 지연: {person.get('delay', 0.0)}초")


# ==========================================
# 4. 정지 상태의 대화 인물 생성
# ==========================================

def create_static_person(world, person):

    x, y = person["start"]

    # 서로 마주 보는 방향
    if person["id"] == "person_3":
        yaw = math.pi / 2

    else:
        yaw = -math.pi / 2

    model = ET.SubElement(
        world,
        "model",
        {"name": person["id"]}
    )

    add_text(model, "static", "true")

    add_text(
        model,
        "pose",
        f"{x} {y} 0 0 0 {yaw}"
    )

    def add_body_part(
        name,
        pose,
        shape,
        dimensions,
        color
    ):

        link = ET.SubElement(
            model,
            "link",
            {"name": name}
        )

        visual = ET.SubElement(
            link,
            "visual",
            {"name": name + "_visual"}
        )

        add_text(visual, "pose", pose)

        geometry = ET.SubElement(
            visual,
            "geometry"
        )

        if shape == "cylinder":

            cylinder = ET.SubElement(
                geometry,
                "cylinder"
            )

            add_text(cylinder, "radius", dimensions[0])
            add_text(cylinder, "length", dimensions[1])

        elif shape == "sphere":

            sphere = ET.SubElement(
                geometry,
                "sphere"
            )

            add_text(sphere, "radius", dimensions[0])

        material = ET.SubElement(
            visual,
            "material"
        )

        add_text(material, "ambient", color)
        add_text(material, "diffuse", color)

    # 몸통
    add_body_part(
        "torso",
        "0 0 1.05 0 0 0",
        "cylinder",
        ["0.18", "0.75"],
        "0.1 0.3 0.8 1"
    )

    # 머리
    add_body_part(
        "head",
        "0 0 1.65 0 0 0",
        "sphere",
        ["0.13"],
        "0.8 0.6 0.45 1"
    )

    # 왼쪽 다리
    add_body_part(
        "left_leg",
        "-0.10 0 0.375 0 0 0",
        "cylinder",
        ["0.07", "0.75"],
        "0.1 0.1 0.4 1"
    )

    # 오른쪽 다리
    add_body_part(
        "right_leg",
        "0.10 0 0.375 0 0 0",
        "cylinder",
        ["0.07", "0.75"],
        "0.1 0.1 0.4 1"
    )

    # 왼쪽 팔
    add_body_part(
        "left_arm",
        "-0.25 0 1.1 0 0 0",
        "cylinder",
        ["0.055", "0.65"],
        "0.8 0.6 0.45 1"
    )

    # 오른쪽 팔
    add_body_part(
        "right_arm",
        "0.25 0 1.1 0 0 0",
        "cylinder",
        ["0.055", "0.65"],
        "0.8 0.6 0.45 1"
    )

    print(f"\n대화 인물 생성: {person['id']}")
    print(f"위치: ({x}, {y})")


# ==========================================
# 5. Gazebo 월드 생성
# ==========================================

def create_world():

    sdf = ET.Element(
        "sdf",
        {"version": "1.9"}
    )

    world = ET.SubElement(
        sdf,
        "world",
        {"name": "office_dynamic"}
    )

    # 물리 설정
    physics = ET.SubElement(
        world,
        "physics",
        {
            "name": "1ms",
            "type": "ignored"
        }
    )

    add_text(physics, "max_step_size", "0.001")
    add_text(physics, "real_time_factor", "1")

    # Gazebo 시스템 플러그인
    plugins = [
        (
            "gz-sim-physics-system",
            "gz::sim::systems::Physics"
        ),
        (
            "gz-sim-user-commands-system",
            "gz::sim::systems::UserCommands"
        ),
        (
            "gz-sim-scene-broadcaster-system",
            "gz::sim::systems::SceneBroadcaster"
        )
    ]

    for filename, name in plugins:

        ET.SubElement(
            world,
            "plugin",
            {
                "filename": filename,
                "name": name
            }
        )

    # 바닥
    ground = ET.SubElement(
        world,
        "model",
        {"name": "ground_plane"}
    )

    add_text(ground, "static", "true")

    link = ET.SubElement(
        ground,
        "link",
        {"name": "link"}
    )

    for tag in ["collision", "visual"]:

        element = ET.SubElement(
            link,
            tag,
            {"name": tag}
        )

        geometry = ET.SubElement(
            element,
            "geometry"
        )

        plane = ET.SubElement(
            geometry,
            "plane"
        )

        add_text(plane, "normal", "0 0 1")
        add_text(plane, "size", "100 100")

    # 조명
    light = ET.SubElement(
        world,
        "light",
        {
            "name": "sun",
            "type": "directional"
        }
    )

    add_text(light, "pose", "0 0 10 0 0 0")
    add_text(light, "direction", "-0.5 0.5 -1")
    add_text(light, "diffuse", "0.8 0.8 0.8 1")
    add_text(light, "specular", "0.2 0.2 0.2 1")

    return sdf, world


# ==========================================
# 6. 메인 실행 함수
# ==========================================

def main():

    parser = argparse.ArgumentParser(
        description="Office Dynamic World Generator"
    )

    parser.add_argument(
        "--scenario",
        required=True,
        help="O1, O2, O3 또는 01, 02, 03"
    )

    args = parser.parse_args()

    # 시나리오 이름 통일
    scenario_map = {
        "1": "O1",
        "01": "O1",
        "O1": "O1",
        "2": "O2",
        "02": "O2",
        "O2": "O2",
        "3": "O3",
        "03": "O3",
        "O3": "O3"
    }

    scenario_input = args.scenario.upper()

    if scenario_input not in scenario_map:

        raise ValueError(
            "시나리오는 O1, O2, O3 중 하나를 입력하세요."
        )

    scenario = scenario_map[scenario_input]

    # JSON 읽기
    with open(
        CONFIG_FILE,
        "r",
        encoding="utf-8"
    ) as file:

        data = json.load(file)

    # 월드 생성
    sdf, world = create_world()

    # 해당 시나리오 사람만 선택
    selected_people = [
        person
        for person in data["pedestrians"]
        if person["scenario"].upper() == scenario
    ]

    print(f"\n===== {scenario} 시나리오 =====")

    if not selected_people:

        print("해당 시나리오의 객체가 없습니다.")
        return

    # 객체 생성
    for person in selected_people:

        if person["behavior"] == "talk":

            create_static_person(world, person)

        else:

            create_actor(world, person)

    # XML 들여쓰기
    ET.indent(
        sdf,
        space="  "
    )

    # 결과 파일 저장
    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True
    )

    output_file = OUTPUT_DIR / f"{scenario.lower()}.sdf"

    ET.ElementTree(sdf).write(
        output_file,
        encoding="utf-8",
        xml_declaration=True
    )

    print("\n==============================")
    print("시나리오 파일 생성 완료!")
    print(f"저장 위치: {output_file}")
    print("==============================")


if __name__ == "__main__":

    main()
