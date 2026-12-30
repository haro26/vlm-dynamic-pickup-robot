"""
가상환경 패키지를 시스템 파이썬에서도 찾게 한다.

ros2 run / ros2 launch는 시스템 파이썬으로 노드를 띄우므로 torch, openvino가 보이지 않는다.
numpy를 import 하기 전에 use_venv()를 부르면 가상환경의 site-packages를 맨 앞에 넣는다.
위치는 환경변수 VDP_VENV로 바꾼다(기본 ~/venvs/vdp_perception).
"""
import glob
import os
import sys


def use_venv():
    """가상환경 site-packages를 sys.path 맨 앞에 넣고 경로를 돌려준다. 없으면 None."""
    root = os.environ.get('VDP_VENV', os.path.expanduser('~/venvs/vdp_perception'))
    ver = f'python{sys.version_info.major}.{sys.version_info.minor}'
    for p in glob.glob(os.path.join(root, 'lib', ver, 'site-packages')):
        if p in sys.path:
            sys.path.remove(p)
        sys.path.insert(0, p)
        return p
    return None
