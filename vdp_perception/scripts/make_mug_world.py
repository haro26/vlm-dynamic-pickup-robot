"""
시험 월드의 파란 머그를 다른 GoogleResearch 머그로 바꾼 월드를 만든다.

사용: python3 make_mug_world.py <원본.sdf> white|kristen <출력.sdf>
"""
import sys

BLUE = ('cup_blue', 'Cole_Hardware_Mug_Classic_Blue', '-0.0022 0.0201 0 0 0 1.5708')
MUGS = {   # 이름, Fuel 모델, 메쉬를 몸통 축에 맞추는 이동량 (둘 다 CC-BY 4.0)
    'white': ('cup_white', 'Threshold_Porcelain_Coffee_Mug_All_Over_Bead_White',
              '-0.0018 -0.0169 0 0 0 1.5708'),
    'kristen': ('cup_kristen', 'ACE_Coffee_Mug_Kristen_16_oz_cup',
                '-0.0011 0.0178 0 0 0 1.5708'),
}

src, mug, dst = sys.argv[1:4]
sdf = open(src).read()
i = sdf.index('<model name="cup_blue">')          # 위쪽 설명 주석은 건드리지 않는다
body = sdf[i:]
for old, new in zip(BLUE, MUGS[mug]):
    if old not in body:
        sys.exit(f'월드에서 {old}를 찾지 못했다')
    body = body.replace(old, new)
open(dst, 'w').write(sdf[:i] + body)
