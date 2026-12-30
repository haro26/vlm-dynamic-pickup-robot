"""출력 메시지를 만드는 곳. 팀 공용 메시지가 확정되면 이 파일만 바꾸면 된다."""
import json
import math

from geometry_msgs.msg import Point
from std_msgs.msg import String
from vision_msgs.msg import (Detection2D, Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)
from visualization_msgs.msg import Marker, MarkerArray

TOPIC_DETECTIONS_2D = '/perception/detections_2d'
TOPIC_TRACKED = '/perception/tracked_objects'
TOPIC_TRACKED_JSON = '/perception/tracked_objects_json'
TOPIC_MARKERS = '/perception/markers'
TOPIC_DEBUG_IMAGE = '/perception/debug_image'

COLORS = {'cup': (0.1, 0.9, 0.2), 'person': (1.0, 0.4, 0.1)}


def _hypothesis(cls, score):
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = cls
    h.hypothesis.score = float(score)
    return h


def to_detection2d_array(header, detections):
    out = Detection2DArray(header=header)
    for d in detections:
        m = Detection2D(header=header)
        x1, y1, x2, y2 = d.box
        m.bbox.center.position.x, m.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
        m.bbox.size_x, m.bbox.size_y = x2 - x1, y2 - y1
        m.results.append(_hypothesis(d.cls, d.score))
        out.detections.append(m)
    return out


def from_detection2d(m):
    """(클래스, 점수, (x1, y1, x2, y2))."""
    c, h = m.bbox.center.position, m.results[0].hypothesis
    w, hh = m.bbox.size_x / 2, m.bbox.size_y / 2
    return h.class_id, h.score, (c.x - w, c.y - hh, c.x + w, c.y + hh)


def to_detection3d_array(header, tracks):
    out = Detection3DArray(header=header)
    for t in tracks:
        m = Detection3D(header=header, id=str(t.id))
        h = _hypothesis(t.cls, t.score)
        p = t.kf.position
        for pose in (m.bbox.center, h.pose.pose):
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p)
            pose.orientation.w = 1.0
        for i in range(3):
            h.pose.covariance[7 * i] = float(t.kf.P[i, i])
        m.bbox.size.x, m.bbox.size.y, m.bbox.size.z = (float(v) for v in t.size)
        m.results.append(h)
        out.detections.append(m)
    return out


def to_json(header, tracks):
    objs = []
    for t in tracks:
        p, v = t.kf.position, t.kf.velocity
        objs.append({
            'id': t.id, 'class': t.cls, 'score': round(float(t.score), 3),
            'position': [round(float(i), 4) for i in p],
            'velocity': [round(float(i), 4) for i in v],
            'speed': round(math.hypot(v[0], v[1]), 4),
            'age': round(t.stamp - t.first_seen, 3),
            'since_seen': round(t.stamp - t.last_seen, 3),
            'box': [round(float(i), 1) for i in t.box] if t.box else None})
    return String(data=json.dumps({
        'stamp': {'sec': header.stamp.sec, 'nanosec': header.stamp.nanosec},
        'frame_id': header.frame_id, 'objects': objs}))


def to_markers(header, tracks):
    """매번 지우고 다시 그린다. 위치 구, ID 글자, 1초 뒤 위치까지의 속도 화살표."""
    out = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])

    def add(ns, t, typ):
        m = Marker(header=header, ns=ns, id=t.id, type=typ, action=Marker.ADD)
        m.color.r, m.color.g, m.color.b = COLORS.get(t.cls, (0.7, 0.7, 0.7))
        m.color.a = 0.9
        m.pose.orientation.w = 1.0
        out.markers.append(m)
        return m

    for t in tracks:
        x, y, z = (float(v) for v in t.kf.position)
        vx, vy = (float(v) for v in t.kf.velocity[:2])
        s = 0.1 if t.cls == 'cup' else 0.3
        m = add('position', t, Marker.SPHERE)
        m.pose.position = Point(x=x, y=y, z=z)
        m.scale.x = m.scale.y = m.scale.z = s
        m = add('label', t, Marker.TEXT_VIEW_FACING)
        m.pose.position = Point(x=x, y=y, z=z + s + 0.15)
        m.scale.z = 0.15
        m.text = f'{t.cls} #{t.id} {math.hypot(vx, vy):.2f}m/s'
        if math.hypot(vx, vy) > 0.1:
            m = add('velocity', t, Marker.ARROW)
            m.points = [Point(x=x, y=y, z=z), Point(x=x + vx, y=y + vy, z=z)]
            m.scale.x, m.scale.y, m.scale.z = 0.04, 0.09, 0.12
    return out
