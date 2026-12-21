"""9번 교시에서 그리퍼 변경 없는 양팔 구간만 추출한다."""
from hashlib import sha256
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parents[1]/'tools/jetcobot_tool/motions/9_볶음밥_조합_웍질·젓기_자연스럽게.json'
OUTPUT = ROOT/'config/motions/wok_9.json'


def extract():
    raw = SOURCE.read_bytes()
    data = json.loads(raw)
    tracks = {}
    for arm, robot, mount, part in [('cook_arm_b', 'jetcobot_aab4', 'robot2', data),
                                    ('cook_arm_a', 'jetcobot_aa85', 'robot1', data['partner'])]:
        assert (part['robot'], part['mount']) == (robot, mount)
        assert not any(18.2 <= t <= 49 for t, _ in part.get('gripper', []))
        rows = []
        for point in part['points']:
            stamp = point['time_from_start']
            ns = stamp['sec'] * 10**9 + stamp['nanosec']
            if 18_200_000_000 <= ns <= 49_000_000_000:
                assert ns == 18_200_000_000 + len(rows)*50_000_000
                rows.append([round(math.degrees(v), 2) for v in point['positions']])
        assert len(rows) == 617
        tracks[arm] = rows
    return dict(source=SOURCE.name, sha256=sha256(raw).hexdigest(), start=18.2,
                dt=0.05, tracks=tracks)


if __name__ == '__main__':
    OUTPUT.write_text(json.dumps(extract(), ensure_ascii=False).replace('], [', '],\n[')+'\n')
    print(sha256(OUTPUT.read_bytes()).hexdigest())
