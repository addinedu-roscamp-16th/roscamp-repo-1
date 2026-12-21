#!/usr/bin/env python3
"""팔 손목 카메라 송신기(Camera Streamer, 팔 Pi 에서): RTP/JPEG 미리보기 + 새 사진 PNG 스냅샷(TCP).

[신규 2026-12-18] aa1f 접시 옮기기(transfer_plate): 2026-12-16~17 aa1f·aa85 실험에서 쓴 송신기
(jetcobot_camera_sender.py)를 팀 패키지로 옮김. 카메라 파이프라인과 스냅샷 규약은
그대로다(arm_vision.snap 이 받음: 'SNAP\\n' → 'PNG1' + 길이 + PNG). 바뀐 점:
  - --arm <팔 이름>: arm_data/<팔 이름>/calib.json 의 camera 값을 기본값으로 씀
    (명령줄 값이 우선). 보정값과 카메라 주소를 팔마다 한 곳에서 관리.
  - 스냅샷 허용 주소: 미리보기 PC 하나만 받던 것에 이 Pi 자신(127.0.0.1, bind 주소)을
    더함. 팀 구동부(cook_arm_driver)가 Pi 안에서 사진을 받기 때문(--allow 로 더 추가).
카메라를 여는 프로그램은 이것 하나뿐이다(v4l2src 한 개, 두 갈래가 같은 프레임을 씀).
로봇 SDK·시리얼은 쓰지 않는다. 시스템 Python 의 gi(GStreamer)가 필요하다.
실행: python3 -m frybot_arm.vision.arm_camera_sender --arm jetcobot_aa1f
      (상시 실행은 systemd/frybot-arm-camera@.service)
"""
import argparse
import json
from pathlib import Path
import socketserver
import struct
import threading
import zlib


def _png_chunk(chunk_type, data):
    checksum = zlib.crc32(chunk_type + data) & 0xFFFFFFFF
    return struct.pack('!I', len(data)) + chunk_type + data + struct.pack('!I', checksum)


def rgb_to_png(rgb_bytes, width, height):
    """Encode one packed RGB GstBuffer as a lossless PNG, including row padding."""
    if not (0 < width <= 4096 and 0 < height <= 4096):
        raise ValueError('Invalid image dimensions')
    channels_per_row = width * 3
    if len(rgb_bytes) % height:
        raise ValueError('RGB buffer has unexpected length/stride')
    stride = len(rgb_bytes) // height
    if stride < channels_per_row or stride > channels_per_row + 64:
        raise ValueError('Unexpected packed RGB row stride')
    scanlines = b''.join(
        b'\x00' + rgb_bytes[y * stride:y * stride + channels_per_row]
        for y in range(height)
    )
    ihdr = struct.pack('!IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return (b'\x89PNG\r\n\x1a\n' + _png_chunk(b'IHDR', ihdr)
            + _png_chunk(b'IDAT', zlib.compress(scanlines, level=3))
            + _png_chunk(b'IEND', b''))


# calib.json 의 camera 키 → 명령줄 옵션
_CAL_KEYS = {'device': 'camera', 'host': 'bind_ip', 'pc_ip': 'pc_ip', 'preview_port': 'preview_port',
             'port': 'capture_port', 'width': 'width', 'height': 'height', 'fps': 'fps'}


def arm_camera(arm_id):
    """arm_data/<arm_id>/calib.json 의 camera 값(옵션 이름으로). numpy·OpenCV 없이 읽음."""
    # [수정 2026-12-19] 패키지 정리: vision/ 로 옮겨져 arm_data 는 한 단계 위
    path = Path(__file__).resolve().parents[1] / 'arm_data' / arm_id / 'calib.json'
    cam = json.loads(path.read_text(encoding='utf-8')).get('camera', {})
    return {_CAL_KEYS[k]: v for k, v in cam.items() if k in _CAL_KEYS}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', default=None, help='팔 이름(arm_data/<팔 이름>/calib.json 의 camera 값을 기본값으로)')
    parser.add_argument('--camera', default='/dev/jetcocam0')
    parser.add_argument('--bind-ip', default='192.168.6.1')
    parser.add_argument('--pc-ip', default='192.168.6.3')
    parser.add_argument('--preview-port', type=int, default=55004)
    parser.add_argument('--capture-port', type=int, default=55005)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=5)
    parser.add_argument('--jpeg-quality', type=int, default=80)
    parser.add_argument('--allow', default='', help='스냅샷을 더 허용할 주소(쉼표로)')
    pre, _ = parser.parse_known_args()
    if pre.arm:
        parser.set_defaults(**arm_camera(pre.arm))
    args = parser.parse_args()
    allowed = {args.pc_ip, '127.0.0.1', args.bind_ip} | {a for a in args.allow.split(',') if a}
    if not (1 <= args.fps <= 30 and 1 <= args.jpeg_quality <= 100):
        parser.error('Bad FPS or JPEG quality')

    import gi
    gi.require_version('Gst', '1.0')
    from gi.repository import Gst
    Gst.init(None)

    # IMPORTANT: Only v4l2src opens the camera. Both branches use its frames.
    pipeline_string = (
        f'v4l2src device={args.camera} do-timestamp=true '
        f'! video/x-raw,format=YUY2,width={args.width},height={args.height},framerate={args.fps}/1 '
        '! tee name=split '
        'split. ! queue max-size-buffers=2 leaky=downstream '
        '! videoconvert ! video/x-raw,format=I420 '
        f'! jpegenc quality={args.jpeg_quality} ! rtpjpegpay pt=26 mtu=1200 '
        f'! udpsink host={args.pc_ip} port={args.preview_port} sync=false async=false '
        'split. ! queue max-size-buffers=1 leaky=downstream '
        '! videoconvert ! video/x-raw,format=RGB '
        '! appsink name=snapshot_sink emit-signals=false sync=false max-buffers=1 drop=true'
    )
    pipeline = Gst.parse_launch(pipeline_string)
    sink = pipeline.get_by_name('snapshot_sink')
    bus = pipeline.get_bus()
    snapshot_lock = threading.Lock()

    class RestrictedCaptureServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

        def verify_request(self, request, client_address):
            if client_address[0] not in allowed:
                print(f'[REJECT] Unexpected client: {client_address[0]}', flush=True)
                return False
            return super().verify_request(request, client_address)

    class CaptureRequest(socketserver.BaseRequestHandler):
        def handle(self):
            self.request.settimeout(7)
            try:
                cmd = self.request.recv(16).strip()
                if cmd != b'SNAP':
                    self.request.sendall(b'ERR0Unsupported request')
                    return
                with snapshot_lock:
                    # Drain the currently queued sample, then wait for a newer frame.
                    for _ in range(3):
                        if sink.emit('try-pull-sample', 0) is None:
                            break
                    sample = sink.emit('try-pull-sample', 4 * Gst.SECOND)
                    if sample is None:
                        raise RuntimeError('No new camera sample within 4s')
                    caps = sample.get_caps().get_structure(0)
                    width = caps.get_value('width')
                    height = caps.get_value('height')
                    buffer = sample.get_buffer()
                    ok, mapping = buffer.map(Gst.MapFlags.READ)
                    if not ok:
                        raise RuntimeError('Unable to map camera sample')
                    try:
                        raw = bytes(mapping.data)
                    finally:
                        buffer.unmap(mapping)
                    png = rgb_to_png(raw, int(width), int(height))
                if len(png) > 12_000_000:
                    raise RuntimeError('PNG too large')
                self.request.sendall(b'PNG1' + struct.pack('!I', len(png)) + png)
                print(f'[SNAP] {width}x{height} PNG sent: {len(png)} bytes', flush=True)
            except (OSError, RuntimeError, ValueError) as error:
                print(f'[SNAP ERROR] {error}', flush=True)
                try:
                    self.request.sendall(b'ERR0' + str(error).encode('utf-8', 'replace')[:240])
                except OSError:
                    pass

    print(f'[INIT] camera={args.camera}, preview=RTP/UDP {args.pc_ip}:{args.preview_port}', flush=True)
    print(f'[INIT] snapshot TCP {args.bind_ip}:{args.capture_port} (allowed clients: {sorted(allowed)})', flush=True)
    server = RestrictedCaptureServer((args.bind_ip, args.capture_port), CaptureRequest)
    try:
        state_change = pipeline.set_state(Gst.State.PLAYING)
        if state_change == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('GStreamer pipeline failed to start')
        state, _, _ = pipeline.get_state(5 * Gst.SECOND)
        if state == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('Camera could not enter PLAYING state')
        print('[READY] Camera pipeline active; Ctrl+C stops only this program', flush=True)
        server.timeout = 0.5
        while True:
            server.handle_request()
            message = bus.timed_pop_filtered(0, Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if message:
                if message.type == Gst.MessageType.ERROR:
                    error, debug = message.parse_error()
                    raise RuntimeError(f'GStreamer: {error}; {debug}')
                raise RuntimeError('Unexpected EOS')
    except KeyboardInterrupt:
        print('\n[STOP] User requested graceful exit', flush=True)
    finally:
        server.server_close()
        pipeline.set_state(Gst.State.NULL)
        print('[CLOSED] Released only this camera pipeline', flush=True)


if __name__ == '__main__':
    main()
