"""9번 웍질과 젓기. 두 팔에 같은 재생 시각을 보내며 관절값은 로컬에서만 읽는다."""
from hashlib import sha256
import json
import math
from pathlib import Path
import threading
import time
import uuid

from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from frybot_arm import ARM_IDS
from frybot_arm.arms.aa85 import aa85_motions
from frybot_arm.arms.aab4 import aab4_motions
from frybot_arm.core import joint_motion

PAIR = 'WOK_COOP'
PREVIEW = 'COOK_FRIED_RICE_WOK_SIM'
JOBS = (PAIR, PREVIEW)
CHECK = 'WOK_SIM_CHECK'
CHILD = 'WOK_SYNC_TRACK'
TOPIC = '/frybot_arm/wok_clock'
DIGEST = '5d063274ab47844913495e87f2be06db6fb7b98ca2c6321542a81b67d1408dad'
HZ = 30
GAP = .25
WAIT = 5.
A, B = ARM_IDS


def _join(q, r):
    # HTML의 5초 표시용 연결. 실물 드라이버에서는 생성하지 않는다.
    for i in range(100):
        u = (1 - math.cos(math.pi*i/100))/2
        yield [round(x+u*(y-x), 5) for x, y in zip(q, r)]


def tracks(preview=False):
    path = Path(get_package_share_directory('frybot_arm'))/'config/motions/wok_9.json'
    data = path.read_bytes()
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError('WOK_DATA_MISMATCH')
    angles = json.loads(data)['tracks']
    if preview:
        for arm, q in [(A, aa85_motions.POSE_8), (B, aab4_motions.WOK_STANDBY)]:
            rows = angles[arm]
            angles[arm] = [*_join(q, rows[0]), *rows[:-1], *_join(rows[-1], q), q]
    for rows in angles.values():
        for row in rows:
            joint_motion.check_angles(row)
        issue = joint_motion.j6_path_error(
            ((i, q[5]) for i, q in enumerate(rows)), continuous=True)
        if issue:
            raise ValueError(issue)
    return angles


def duration(job):
    return 40.8 if job == PREVIEW else 30.8


class Conductor:
    """두 액션 수락과 양쪽 준비 확인 후 시각 0부터 시작한다. PC 단조 시계만 사용."""

    def __init__(self, publisher, job):
        self.pub = publisher
        self.session = uuid.uuid4().hex
        self.last = round(duration(job)*HZ)
        self.seen = {}
        self.lock = threading.Lock()
        self.created = time.monotonic()
        self.start = None
        self.frame = -2
        self.sent = 0.

    def observe(self, arm, feedback):
        # 다른 액션의 피드백은 rclpy의 goal UUID로 분리된다.
        label = feedback.phase.split(':')[-1]
        if label in ('armed', 'synced'):
            with self.lock:
                self.seen[arm] = (label, time.monotonic())

    def pulse(self):
        now = time.monotonic()
        with self.lock:
            seen = self.seen.copy()
        if self.frame == self.last:
            return ''
        if self.start is None:
            if now - self.created > WAIT:
                return 'WOK_SYNC_TIMEOUT'
            if set(seen) != set(ARM_IDS):
                return ''
            if all(v[0] == 'synced' for v in seen.values()):
                self.start = now
            elif now - self.sent < .05:
                return ''
        if any(now - t > GAP for _, t in seen.values()):
            return 'WOK_FEEDBACK_LOST'
        frame = -1 if self.start is None else min(self.last, int((now-self.start)*HZ))
        if frame >= 0 and frame == self.frame:
            return ''
        if self.frame >= 0 and now - self.sent >= GAP:
            return 'WOK_CLOCK_LOST'
        self.pub.publish(String(data=f'{self.session}:{frame}'))
        self.frame, self.sent = frame, now
        return ''


class Clock:
    """팔별 수신함. 준비 중인 세션의 번호가 증가하는 시각만 받는다."""

    def __init__(self):
        self.cv = threading.Condition()
        self.session = None

    def receive(self, msg):
        session, _, text = msg.data.partition(':')
        with self.cv:
            if session != self.session or len(text) > 5:
                return
            try:
                frame = int(text)
            except ValueError:
                return
            if -1 <= frame <= self.last and frame > self.frame:
                self.frame, self.stamp = frame, time.monotonic()
                self.cv.notify_all()

    def play(self, runner, rows, token, speed, stop, feedback, arm, preview):
        with self.cv:
            self.session, self.frame = token, -2
            self.last = round((len(rows)-1)*HZ/20)
        try:
            return self._follow(runner, rows, speed, stop, feedback, arm, preview)
        finally:
            with self.cv:
                self.session = None

    def _follow(self, runner, rows, speed, stop, fb, arm, preview):
        times = [i/20 for i in range(len(rows))]
        motion = {A: aa85_motions.wok_stir, B: aab4_motions.wok_toss}[arm]
        trace = runner.record_stage('wok', preview=preview, speed=speed, sent=0)
        next_check = ping = 0.
        lag_since = None
        deadline = time.monotonic() + WAIT
        current = -2
        previous = None
        while current < self.last:
            if stop():
                return 'CANCELED'
            now = time.monotonic()
            if now >= deadline:
                return 'WOK_CLOCK_LOST'
            if now >= next_check:
                fault = joint_motion.error_reason(joint_motion.read_error(runner))
                if fault:
                    return fault
                q = runner.read_angles()
                if q is None:
                    return 'ARM_OFFLINE'
                joint_motion.check_angles(q)
                if current < 0 and max(abs(x-y) for x, y in zip(q, rows[0])) >= min(
                        3., runner.cfg['tolerance_deg']):
                    return 'ENTRY_MISMATCH'
                if previous is not None:
                    error = max(abs(x-y) for x, y in zip(q, previous))
                    trace.update(max_error_deg=round(max(error, trace.get('max_error_deg', 0)), 2))
                    # 시작과 끝이 거의 같아 정지한 팔도 끝점 검사만으로는 통과할 수 있다.
                    if error >= 6.:
                        if lag_since is None:
                            lag_since = now
                        elif now - lag_since >= .2:
                            return f'WOK_TRACKING_ERROR delta={error:.2f}'
                    else:
                        lag_since = None
                next_check = now + .1
            if now >= ping:
                fb('armed' if current == -2 else 'synced', max(0, current)/self.last)
                ping = now + .05
            with self.cv:
                if self.frame == current:
                    self.cv.wait(.02)
                    continue
                frame, stamp = self.frame, self.stamp
            if frame == -1:
                current, ping = -1, 0.
                continue
            if current == -2 or time.monotonic() - stamp >= GAP or stamp >= deadline:
                return 'WOK_CLOCK_LOST'
            deadline = stamp + GAP
            t = frame/HZ
            # 시간축은 공통, 현장 장비 간 wall clock 동기화에 의존하지 않는다.
            label, angles = motion(times, rows, t, 5 if preview else 0)
            target = [round(x, 2) for x in angles]
            if previous != target:
                with runner.lock:
                    if stop():
                        return 'CANCELED'
                    if time.monotonic() >= deadline:
                        return 'WOK_CLOCK_LOST'
                    runner.b.stream_angles(target, speed)
                trace.update(sent=trace['sent']+1, frame=frame)
                previous = target
            if frame//6 != current//6 or frame == self.last:
                fb(label, frame/self.last)
            current = frame
        return 'OK'
