"""Inventory USB video devices and compare capture modes using real frames."""
import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path


def read(path):
    return path.read_text().strip() if path.is_file() else ""


def command(*args):
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=10)
        return (result.stdout + result.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as error:
        return str(error)


def advertised(usb):
    # UVC VideoStreaming descriptors. Intervals are in units of 100 ns.
    data = (usb / "descriptors").read_bytes()
    offset, streaming, fmt = 0, False, None
    result = []
    while offset + 2 <= len(data):
        length, kind = data[offset:offset + 2]
        d = data[offset:offset + length]
        if length < 2 or len(d) < length:
            break
        offset += length
        if kind == 4 and length >= 9:
            streaming, fmt = d[5:7] == bytes([14, 2]), None
        elif streaming and kind == 36 and length >= 3:
            if d[2] in (4, 6):
                fmt = "MJPG" if d[2] == 6 else d[5:9].decode("ascii", "replace")
            elif d[2] in (5, 7) and length >= 26 and fmt and d[25]:
                intervals = [int.from_bytes(d[n:n+4], "little") for n in range(26, min(length, 26+4*d[25])-3, 4)]
                result.append(dict(format=fmt, width=int.from_bytes(d[5:7], "little"),
                                   height=int.from_bytes(d[7:9], "little"),
                                   fps=[round(1e7/i, 3) for i in intervals if i]))
    return result


def capture(index, mode):
    import cv2
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise RuntimeError("open failed")
        if mode:
            fmt, w, h, fps = mode
            for key, value in [(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt)),
                               (cv2.CAP_PROP_FRAME_WIDTH, w), (cv2.CAP_PROP_FRAME_HEIGHT, h),
                               (cv2.CAP_PROP_FPS, fps)]:
                cap.set(key, value)
        for _ in range(4):
            if not cap.grab():
                raise RuntimeError("no frame during camera warm-up")
        times = []
        while len(times) < 30:
            ok, frame = cap.read()
            if not ok or frame is None or not frame.size:
                raise RuntimeError("no frame")
            times.append(time.monotonic())
            if len(times) >= 5 and times[-1] - times[0] >= 2:
                break
        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC)) & 0xffffffff
        actual = [fourcc.to_bytes(4, "little").decode("ascii", "replace"), int(frame.shape[1]),
                  int(frame.shape[0]), cap.get(cv2.CAP_PROP_FPS)]
        return dict(requested=mode, actual=actual, frames=len(times),
                    measured_fps=round((len(times)-1)/(times[-1]-times[0]), 2), backend=cap.getBackendName())
    finally:
        cap.release()


# [수정 2026-12-10] LAB_CAMERA_MODE(예: YUYV:640x360@30)로 해상도 고정.
# v4l2-ctl 이 없으면 목록이 비어 기본 640x480(4:3)으로 열려 좌우가 잘렸음.
def fixed_mode(text):
    """환경 변수 값 'FMT:WxH@FPS' 를 [FMT, W, H, FPS] 로 바꿉니다.

    Args:
        text: 'YUYV:640x360@30' 형식 문자열. 비어 있으면 고정하지 않음.

    Returns:
        [포맷, 너비, 높이, fps] 목록, 값이 비면 None.

    Raises:
        ValueError: 형식이 맞지 않을 때.
    """
    text = (text or "").strip()
    if not text:
        return None
    match = re.fullmatch(r"(\w{4}):(\d+)x(\d+)@([\d.]+)", text)
    if not match:
        raise ValueError(f"LAB_CAMERA_MODE 형식 오류: {text!r}")
    return [match[1], int(match[2]), int(match[3]), float(match[4])]


def parse_modes(listing):
    # [수정 2026-12-10] 고정 해상도가 있으면 그것만 시험
    fixed = fixed_mode(os.environ.get("LAB_CAMERA_MODE"))
    if fixed:
        return [fixed]
    fmt, size, modes = None, None, {}
    for line in listing.splitlines():
        match = re.search(r"\[\d+\]: '(.{4})'", line)
        if match:
            fmt, size = match[1], None
        match = re.search(r"Size: Discrete (\d+)x(\d+)", line)
        if match:
            size = (int(match[1]), int(match[2]))
        match = re.search(r"\(([\d.]+) fps\)", line)
        if fmt and size and match:
            modes.setdefault((fmt, *size), []).append(float(match[1]))
    choices = [(f, w, h, min(rates, key=lambda r: abs(30-r))) for (f,w,h), rates in modes.items()
               if f in ("MJPG", "YUYV") and (w,h) in [(1920,1080),(1280,720),(640,480)]]
    return choices or [None]


def camera_history(output):
    if output is None:
        return {}
    known = {}
    for path in sorted(output.parent.parent.glob("*/hardware*.json"), reverse=True):
        try:
            report = json.loads(path.read_text())
            nodes = {n["node"]: n for n in report["devices"]}
            for cam in report.get("cameras") or [report.get("selected")]:
                if not cam:
                    continue
                node = nodes.get(f"/dev/video{cam['index']}", {})
                port = cam.get("port_identity") or next((s for s in node.get("udev_links", [])
                                                         if s.startswith("v4l/by-path/")), None)
                if port:
                    known.setdefault((cam.get("reported_identity", cam["identity"]), port), cam)
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return known


def camera_choices(candidates, known=None):
    """One readable capture node/mode per physical USB camera."""
    best = {}
    for score, camera in candidates:
        port = camera["usb_port"]
        if port not in best or score > best[port][0]:
            best[port] = (score, camera)
    cameras = [cam.copy() for _, cam in sorted(best.values(), key=lambda x: x[0], reverse=True)]
    known = known or {}
    assigned = set()
    for cam in cameras:
        # Identical serial-less devices can advertise the very same by-id alias.
        alias, port = cam["identity"], cam["port_identity"]
        cam["reported_identity"] = alias
        previous = known.get((alias, port))
        collision = sum(c["identity"] == alias for _, c in best.values()) > 1
        if collision or any(a == alias and c.get("port_bound") for (a, _), c in known.items()):
            key = previous["identity"] if previous else port
            if key in assigned:
                key = port
            cam.update(identity=key, id="usb-" + hashlib.sha256(key.encode()).hexdigest()[:10])
            cam["port_bound"] = True
        assigned.add(cam["identity"])
    return cameras


def inventory(known=None, cached=None):
    devices, candidates = [], []
    for entry in sorted(Path("/sys/class/video4linux").glob("video*")):
        usb = next((p for p in entry.resolve().parents if (p / "idVendor").exists()), None)
        dev = Path("/dev") / entry.name
        # Apply the same device selection to initial probes and dashboard rescans.
        allowed = os.environ.get("FRYBOT_CAMERA_PATHS")
        if allowed and not any(Path(path).resolve() == dev for path in allowed.split(":")):
            continue
        record = dict(node=str(dev), name=read(entry / "name"), device_number=read(entry / "dev"),
                      sysfs=str(entry.resolve()), node_visible=dev.is_char_device())
        devices.append(record)
        udev = Path("/run/udev/data") / ("c" + record["device_number"])
        record["udev_links"] = [l[2:] for l in read(udev).splitlines() if l.startswith("S:v4l/")]
        if not usb:
            continue
        record.update(usb=usb.name, vendor=read(usb / "idVendor"), product=read(usb / "idProduct"),
                      removable=read(usb / "removable"))
        # udev can report both usb- and usbv2- paths in either order. Keep the
        # saved port for duplicate models so their ROIs survive another scan.
        paths = sorted(s for s in record["udev_links"] if s.startswith("v4l/by-path/"))
        alias = next((s for s in record["udev_links"] if s.startswith("v4l/by-id/")), None)
        paths = paths or [f"{usb.name}/video-index{read(entry / 'index')}"]
        port_key = next((p for p in paths if (alias or p, p) in (cached or {})), None)
        if port_key is None:
            port_key = next((p for p in paths if (alias or p, p) in (known or {})), paths[0])
        key = alias or port_key
        previous = (cached or {}).get((key, port_key))
        if previous and dev.is_char_device():
            # The camera may be streaming. Reuse its measured mode without reopening it.
            cam = dict(previous, index=int(entry.name[5:]), identity=key)
            _, w, h, _ = cam["mode"]["actual"]
            rate = cam["mode"]["measured_fps"]
            candidates.append(((record["removable"] == "removable", rate >= 15, w*h, rate), cam))
            continue
        try:
            record["uvc_modes"] = advertised(usb)
        except OSError as error:
            record["descriptor_error"] = str(error)
        listing = command("v4l2-ctl", "-d", str(dev), "--list-formats-ext")
        record["v4l2_formats"] = listing
        record["trials"] = []
        if not dev.is_char_device():
            continue
        for mode in parse_modes(listing):
            try:
                run = subprocess.run([sys.executable, __file__, "--trial", entry.name[5:], json.dumps(mode)],
                                     capture_output=True, text=True, timeout=12)
                if run.returncode:
                    raise RuntimeError(run.stderr.strip()[-500:])
                trial = json.loads(run.stdout)
            except (ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
                record["trials"].append(dict(requested=mode, error=str(error)))
                continue
            record["trials"].append(trial)
            f, w, h, fps = trial["actual"]
            if mode and [f, w, h] != list(mode[:3]):
                continue
            # Prefer a removable camera, then the largest mode sustaining 15 fps.
            rate = trial["measured_fps"]
            score = (record["removable"] == "removable", rate >= 15, w*h if rate >= 15 else rate, rate)
            stable_id = "usb-" + hashlib.sha256(key.encode()).hexdigest()[:10]
            candidates.append((score, dict(id=stable_id, index=int(entry.name[5:]), name=record["name"],
                                           identity=key, mode=trial, usb_port=usb.name, port_identity=port_key,
                                           removable=record["removable"])))
    cameras = camera_choices(candidates, known)
    return dict(devices=devices, selected=cameras[0] if cameras else None, cameras=cameras)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", nargs=2, metavar=("INDEX","MODE"))
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.trial:
        print(json.dumps(capture(int(args.trial[0]), json.loads(args.trial[1]))))
    else:
        report = inventory(camera_history(args.output))
        report["platform"] = {tool: command(*cmd) for tool, cmd in {
            "os": ["lsb_release", "-ds"], "python": [sys.executable, "--version"], "node": ["node", "--version"],
            "npm": ["npm", "--version"], "git": ["git", "--version"], "ffmpeg": ["ffmpeg", "-version"],
            "usb": ["lsusb"], "v4l2": ["v4l2-ctl", "--list-devices"], "nvidia": ["nvidia-smi"],
            "cuda_compiler": ["nvcc", "--version"]}.items()}
        report["nvidia_models"] = [read(p).splitlines()[0] for p in
                                   Path("/proc/driver/nvidia/gpus").glob("*/information")]
        report["by_id"] = {p.name: os.path.realpath(p) for p in Path("/dev/v4l/by-id").glob("*")}
        payload = json.dumps(report, indent=2, ensure_ascii=False)
        if args.output:
            args.output.write_text(payload+"\n")
        print(json.dumps(report["selected"], ensure_ascii=False) if args.output else payload)
        sys.exit(0 if report["selected"] else 2)
