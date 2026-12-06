"""AI Server (separate machine in the architecture; plain Python, no ROS).
  Camera Streamers --UDP--> AI Interface --IPC--> Inference Model
  AI Interface --HTTP POST--> Central Control  (/ai/result)
The 'model' here is a threshold on simulated features; swap InferenceModel for the trained network later.

AI 서버 대역(ROS 없이 단독 실행). 카메라 대역이 보낸 UDP JSON 프레임
(:9100)을 임계값으로 판정해 central_control 의 HTTP(:8100 /ai/result)로
보낸다.
"""
import argparse
# [수정 2026-12-05] 작업 지시 29 Q-1: post 의 예외를 구체 타입으로
import http.client
import json
import os
import socket
# [수정 2026-12-05] 작업 지시 29 11.2 C-1: 깨진 프레임 경고 간격
import time
import urllib.request

# [수정 2026-12-05] 작업 지시 29 11.2 C-1(T-90): 같은 오류 경고 간격(초)
WARN_INTERVAL = 10.0


# 학습 모델 대역: 튀김 익힘 판정, 안내 손님 추적
# ([수정 2026-12-05] 작업 지시 28 10.6: 의자 QR 개수 삭제)
class InferenceModel:
    """Stand-in for the trained models (doneness, chair-QR, guest tracking).

    [수정 2026-12-01] 작업 지시 24 C: 주석 정정: guest() 를 목록에 더함.
    """
    version = 'sim-threshold-0.1'  # 결과의 model_version

    def doneness(self, golden_ratio):
        """튀김 익힘을 판정한다.

        Args:
            golden_ratio: 황금색 픽셀 비율(0~1).

        Returns:
            (판정, 신뢰도). 0.9 이상이면 'DONE', 아니면 'UNDERCOOKED'.
            신뢰도는 0.9 에서 떨어진 정도 + 0.5 라 1 을 넘을 수 있다.
        """
        # the team's OpenCV test: golden pixel ratio 96.2% (done) vs 30.4% (pale)
        return ('DONE' if golden_ratio >= 0.9 else 'UNDERCOOKED'), round(abs(golden_ratio - 0.9) / 0.9 + 0.5, 2)

    # [수정 2026-12-05] 작업 지시 28 10.6 삭제: seat_qr(보이는 의자 QR 수).
    # 의자 QR 을 지우고 자리 점유 카메라 프레임이 착석 인원(occupied)을 바로 줌

    # [수정 2026-11-17] 신규 (UR-03): 안내 중인 손님 추적 (대역)
    def guest(self, distance: float) -> tuple[bool, float]:
        """손님이 보이는지와 거리(m). 2 m 넘게 떨어지면 못 본 것으로 둔다."""
        return distance <= 2.0, round(distance, 3)


class AiInterface:
    """UDP 프레임을 받아 판정 결과를 HTTP 로 보내는 AI Interface 대역.

    Args:
        udp_port: 받을 UDP 포트(0.0.0.0 에 묶음).
        central_url: 결과를 POST 할 central_control 주소.
    """
    # [수정 2026-12-05] 작업 지시 28 10.3: occupancy_extra 인자
    # [수정 2026-12-05] 작업 지시 33: occupancy 인자(False 면 TABLE_OCCUPANCY
    # 를 보내지 않음. 실물 자리 점유 카메라 값과 섞이지 않게)
    def __init__(self, udp_port, central_url, occupancy_extra='',
                 occupancy=True):
        self.model = InferenceModel()
        # 시험용: 테이블 번호 -> 더 앉힐 사람 수(JSON 파일, 프레임마다 읽음)
        self.occupancy_extra = occupancy_extra
        self.occupancy = occupancy
        self.url = central_url
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', udp_port))
        self.last = {}  # (종류, 작업 id) → 직전 판정
        # [수정 2026-12-05] 작업 지시 29 11.2 C-1(T-90): 오류 종류 →
        # (마지막 경고 시각, 그 뒤 버린 수)
        self.warned = {}
        # [수정 2026-12-01] 작업 지시 24 web A-4 삭제: self.frames 카운터(읽는
        # 곳 0건)

    def post(self, result):
        """판정 결과 하나를 central_control 에 POST 한다.

        보내지 못하면 버린다(관제가 아직 안 떴을 때 등).

        Args:
            result: 보낼 dict. model_version 을 덧붙인다.
        """
        result['model_version'] = self.model.version
        # [수정 2026-12-05] 작업 지시 29 Q-1: 이유 없는 except Exception 을
        # 좁힘. urlopen 의 연결 거부·시간 초과·HTTP 오류는 URLError·
        # HTTPError·socket.timeout(모두 OSError), 응답 중 끊김은
        # http.client.HTTPException
        try:
            req = urllib.request.Request(self.url, json.dumps(result).encode(), {'Content-Type': 'application/json'})
            urllib.request.urlopen(req, timeout=0.5).read()
        except (OSError, http.client.HTTPException):
            pass                                  # central control not up yet

    def run(self):
        """UDP 프레임을 끝없이 받아 종류별로 판정해 보낸다.

        fryer → DONENESS, guide → GUEST_TRACK, ceiling → 테이블마다
        TABLE_OCCUPANCY.
        [수정 2026-12-05] 작업 지시 28 10.6: ceiling 의 SEAT_QR 을 지움.
        JSON 이 아니거나 필수 키·값 형식이 틀린 프레임은 그 프레임만 버린다.
        """
        print(f'[ai_server] UDP in :{self.sock.getsockname()[1]}  ->  HTTP out {self.url}', flush=True)
        while True:
            data, _ = self.sock.recvfrom(65535)
            # [수정 2026-12-05] 작업 지시 29 11.2 C-1(T-90): 필수 키가 빠진
            # 프레임 하나의 KeyError 가 수신 루프 전체를 끝냈음. 프레임
            # 단위로 받아 그 프레임만 버리고 경고(간격 제한)
            try:
                self._handle(json.loads(data))
            except (KeyError, ValueError, TypeError) as e:
                self._warn_dropped(e)

    # [수정 2026-12-05] 작업 지시 29 11.2 C-1(T-90): 오류 경고 간격 제한
    def _warn_dropped(self, e: Exception) -> None:
        """버린 프레임을 오류 종류마다 WARN_INTERVAL 초에 한 번만 알린다.

        Args:
            e: 프레임을 처리하다 난 예외.
        """
        kind = type(e).__name__
        now = time.monotonic()
        last, n = self.warned.get(kind, (None, 0))
        if last is not None and now - last < WARN_INTERVAL:
            self.warned[kind] = (last, n + 1)
            return
        more = f' (+{n} more since last warning)' if n else ''
        print(f'[ai_server] dropped frame: {kind}: {e}{more}', flush=True)
        self.warned[kind] = (now, 0)

    # [수정 2026-12-05] 작업 지시 29 11.2 C-1(T-90): run 의 프레임 처리를 뺌
    def _handle(self, f: dict) -> None:
        """프레임 하나를 종류별로 판정해 보낸다.

        Args:
            f: JSON 으로 읽은 프레임.

        Raises:
            KeyError: 필수 키가 없을 때.
            ValueError: 값을 숫자로 바꿀 수 없을 때.
            TypeError: 프레임이나 값의 형식이 틀렸을 때(dict 가 아님 등).
        """
        if f['kind'] == 'fryer':  # 튀김기 카메라(조리 팔)
            decision, conf = self.model.doneness(f['golden_ratio'])
            key = ('d', f['cook_task_id'])  # changed 판단용
            self.post(dict(kind='DONENESS', cook_task_id=f['cook_task_id'],
                           decision=decision, confidence=conf,
                           golden_ratio=f['golden_ratio'],
                           changed=self.last.get(key) != decision,
                           camera=f['camera']))
            self.last[key] = decision
        elif f['kind'] == 'guide':  # AMR 의 손님 추적 카메라
            visible, distance = self.model.guest(float(f['distance']))
            self.post(dict(kind='GUEST_TRACK', robot_id=f['robot_id'],
                           visit_id=f['visit_id'], visible=visible,
                           distance=distance, camera=f['camera']))
        # [수정 2026-12-05] 문구 정정: 프레임 이름 'ceiling' 은 동작
        # 유지용 옛 이름. 로봇 위치 판정 카메라(ceiling_locator)가
        # 아니라 자리 점유 카메라 대역(world_node)
        elif f['kind'] == 'ceiling':  # 매장 자리 점유 카메라(world)
            # [수정 2026-12-05] 작업 지시 33: --no-occupancy 면 보내지 않음
            if not self.occupancy:
                return
            extra = self._extra()
            for t in f['tables']:
                # [수정 2026-12-05] 작업 지시 28 10.6: SEAT_QR 전송 삭제
                # (의자 QR 을 지움). 착석 인원 = 프레임의 occupied +
                # 시험용 추가 인원
                occ = int(t['occupied'])
                occ += extra.get(str(t['table_id']), 0)
                self.post(dict(kind='TABLE_OCCUPANCY',
                               table_id=t['table_id'], seats=t['seats'],
                               occupied_seats=max(0, int(occ)),
                               camera=f['camera']))

    # [수정 2026-12-05] 작업 지시 28 10.3: 신규
    def _extra(self) -> dict:
        """시험용 추가 착석 인원 파일을 읽는다.

        Returns:
            {'테이블 번호': 사람 수}. 파일이 없거나 깨졌으면 빈 dict.
        """
        if not self.occupancy_extra or \
                not os.path.exists(self.occupancy_extra):
            return {}
        try:
            with open(self.occupancy_extra, encoding='utf-8') as fp:
                d = json.load(fp)
        except (OSError, ValueError):
            return {}
        return {str(k): int(v) for k, v in d.items()
                if isinstance(v, int)} if isinstance(d, dict) else {}


def main():
    """AI 서버 대역을 실행한다(--udp-port, --central-url)."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--udp-port', type=int, default=9100)
    ap.add_argument('--central-url', default='http://127.0.0.1:8100/ai/result')
    # [수정 2026-12-05] 작업 지시 28 10.3: 시험용 추가 착석 인원 파일
    ap.add_argument('--occupancy-extra', default='')
    # [수정 2026-12-05] 작업 지시 33: 자리 점유 송신 끄기(실물 카메라 시험)
    ap.add_argument('--no-occupancy', action='store_true')
    a, _ = ap.parse_known_args()
    if a.no_occupancy:
        print('[ai_server] TABLE_OCCUPANCY 송신 끔(--no-occupancy)',
              flush=True)
    try:
        AiInterface(a.udp_port, a.central_url, a.occupancy_extra,
                    not a.no_occupancy).run()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
