"""Find the lab PC's Wi-Fi IPv4 address for an explicitly shared dashboard."""
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import sys


DASHBOARD_HOST = os.environ.get("LAB_DASHBOARD_HOST", "127.0.0.1")
DASHBOARD_URL = f"http://{DASHBOARD_HOST}:5174"


def wifi_address(interfaces, sys_net=Path("/sys/class/net"), interface=None):
    addresses = []
    for entry in interfaces:
        name = entry["ifname"]
        device = sys_net / name
        if interface:
            if name != interface:
                continue
        elif not ((device / "wireless").exists() or (device / "phy80211").exists()):
            continue
        for addr in entry.get("addr_info", []):
            if addr["family"] == "inet" and addr["scope"] == "global":
                ip = ipaddress.IPv4Address(addr["local"])
                if not ip.is_loopback and not ip.is_unspecified:
                    addresses.append((name, str(ip)))
                    break
    if len(addresses) == 1:
        return addresses[0][1]
    if addresses:
        names = ", ".join(name for name, _ in addresses)
        raise ValueError(f"연결된 Wi-Fi가 여러 개입니다 ({names}). LAB_WIFI_INTERFACE로 사용할 장치를 지정하세요.")
    raise ValueError("사용할 IPv4 주소를 찾지 못했습니다. Ubuntu의 Wi-Fi 연결을 확인하세요. "
                     "같은 공유기에 유선 연결한 PC는 LAB_WIFI_INTERFACE에 유선 장치명을 지정하세요.")


if __name__ == "__main__":
    try:
        info = subprocess.check_output(["ip", "-j", "-4", "address", "show", "up"], text=True)
        print(wifi_address(json.loads(info), interface=os.environ.get("LAB_WIFI_INTERFACE")))
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Wi-Fi 주소 확인 실패 · {exc}")
