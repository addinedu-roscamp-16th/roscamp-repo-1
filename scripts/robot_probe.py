# [수정 2026-12-16] 작업 지시 67: 신규
"""CPU·온도·와이파이·허브 화면 나이를 몇 초마다 JSON 한 줄로 낸다.

fleet_run.py 가 로봇에서 SSH 로 한 번만 띄우고(설치 없음) 관제 PC 에서도 같이
쓴다. /proc 과 /sys 만 읽고 프로그램을 새로 띄우지 않는다(속도 제한 파일이 없을
때만 vcgencmd). 받는 쪽이 끊기면 다음 줄을 쓰다가 스스로 끝난다.

출력: cpu(전체 코어 합 100 %), procs(프로그램별, 코어 하나 100 %), self(이
프로그램, 코어 하나 100 %), mem(%), temp(℃), throttled, wifi(dBm),
wifi_changes(연결 바뀐 횟수), hub_age(초), cores.
"""
import glob
import json
import os
import struct
import subprocess
import sys
import time

PERIOD = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
HUB = os.environ.get('CAMERA_SHM') or '/dev/shm/frybot_front_camera'
TICK = os.sysconf('SC_CLK_TCK')
# 명령줄에 든 글 -> 묶음 이름(앞의 것이 먼저)
GROUPS = (
    ('mobile_controller', 'mobile_controller'), ('camera_hub', 'camera_hub'),
    ('aruco_dock', '도킹'), ('robot_expression', 'LCD·LED'),
    ('pinky_emotion', 'LCD·LED'), ('pinky_led', 'LCD·LED'),
    ('controller_server', 'Nav2'), ('planner_server', 'Nav2'),
    ('bt_navigator', 'Nav2'), ('behavior_server', 'Nav2'),
    ('nav2_', 'Nav2'), ('opennav', 'Nav2'), ('amcl', 'Nav2'),
    ('lifecycle_manager', 'Nav2'), ('map_server', 'Nav2'),
    ('sllidar', '라이다'), ('pinky_driver', '모터'),
    ('serving_arm_sim', '팔 대역'), ('robot_state_publisher', 'TF'),
    ('joint_state_publisher', 'TF'), ('robot.launch', '런치'),
    ('task_manager', 'task_manager'), ('central_control', 'central_control'),
    ('fleet_run', 'fleet_run'), ('cam_record', '녹화'),
    ('web_service', 'web_service'))


def read(path, default=''):
    """작은 파일 하나를 읽는다. 없으면 default."""
    try:
        with open(path) as stream:
            return stream.read()
    except OSError:
        return default


def group(pid, comm):
    """프로세스의 묶음 이름."""
    line = read(f'/proc/{pid}/cmdline').replace('\0', ' ')
    return next((name for key, name in GROUPS if key in line), comm)


def throttled(files):
    """get_throttled 값(정수). 읽을 수 없으면 None."""
    try:
        if files:
            return int(read(files[0]).strip() or 'x', 16)
        out = subprocess.run(['vcgencmd', 'get_throttled'], timeout=2,
                             capture_output=True, text=True).stdout
        return int(out.split('=')[1], 16)
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired):
        return None


def hub_age():
    """허브의 최신 화면 나이(초). 허브가 없으면 None(shared_frames 형식)."""
    try:
        with open(HUB, 'rb') as stream:
            head = stream.read(96)
        latest = struct.unpack_from('<Q', head, 24)[0]
        if not latest:
            return None
        stamp = struct.unpack_from('<d', head, 64 + 8 * (latest % 3))[0]
        return round(time.monotonic() - stamp, 2)
    except (OSError, struct.error):
        return None


def main():
    """PERIOD 초마다 한 줄씩 낸다."""
    files = (glob.glob('/sys/devices/platform/*/*firmware*/get_throttled')
             + glob.glob('/sys/devices/platform/*firmware*/get_throttled'))
    names, old, old_cpu, old_t = {}, {}, None, 0.0
    kernel, count = set(), 0  # 커널 스레드는 건너뜀(전체 cpu 에는 들어감)
    while True:
        now, use = time.monotonic(), {}
        if count % 60 == 0:
            kernel.clear()  # 번호가 다시 쓰일 수 있어 가끔 새로 가림
        count += 1
        for pid in filter(str.isdigit, os.listdir('/proc')):
            if pid in kernel:
                continue
            stat = read(f'/proc/{pid}/stat')
            if not stat:
                continue
            comm = stat[stat.find('(') + 1:stat.rfind(')')]
            field = stat[stat.rfind(')') + 2:].split()
            if field[1] == '2' or pid == '2':
                kernel.add(pid)
                continue
            key = (pid, field[19])  # 번호, 시작 시각
            if names.get(key, ('',))[0] != comm:  # 새 것이거나 exec 함
                names[key] = (comm, group(pid, comm))
            use[key] = int(field[11]) + int(field[12])
        cpu = [int(v) for v in read('/proc/stat').split('\n')[0].split()[1:9]]
        if old_cpu:
            span, procs = now - old_t, {}
            for key, ticks in use.items():
                pct = (ticks - old.get(key, 0)) / TICK / span * 100
                name = ('측정' if int(key[0]) == os.getpid()
                        else names[key][1])
                procs[name] = procs.get(name, 0.0) + pct
            total = sum(cpu) - sum(old_cpu)
            idle = cpu[3] + cpu[4] - old_cpu[3] - old_cpu[4]
            mem = dict(line.split(':') for line in
                       read('/proc/meminfo').splitlines()[:3])
            mem = {k: int(v.split()[0]) for k, v in mem.items()}
            wifi = read('/proc/net/wireless').splitlines()[2:]
            iface = wifi[0].split(':')[0].strip() if wifi else ''
            changes = read(f'/sys/class/net/{iface}/carrier_changes').strip()
            temp = read('/sys/class/thermal/thermal_zone0/temp').strip()
            own = procs.pop('측정', 0.0)
            top = sorted(procs.items(), key=lambda kv: -kv[1])[:12]
            print(json.dumps(dict(
                cpu=round(100 * (1 - idle / max(total, 1)), 1),
                cores=os.cpu_count(), self=round(own, 2),
                procs={k: round(v, 1) for k, v in top if v >= 0.5},
                mem=round(100 - 100 * mem['MemAvailable'] / mem['MemTotal'],
                          1),
                temp=int(temp) / 1000 if temp else None,
                throttled=throttled(files),
                wifi=(float(wifi[0].split()[3].rstrip('.')) if wifi
                      else None),
                wifi_changes=int(changes) if changes.isdigit() else None,
                hub_age=hub_age()), ensure_ascii=False), flush=True)
        names = {k: names[k] for k in use}
        old, old_cpu, old_t = use, cpu, now
        time.sleep(PERIOD)


if __name__ == '__main__':
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        os._exit(0)
