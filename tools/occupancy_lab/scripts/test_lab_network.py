import pytest

from lab_network import wifi_address


def iface(name, ip=None):
    return {"ifname": name, "addr_info": [{"family": "inet", "scope": "global", "local": ip}] if ip else []}


def test_select_connected_wifi_among_virtual_and_wired_addresses(tmp_path):
    (tmp_path / "wlo1" / "wireless").mkdir(parents=True)
    (tmp_path / "wlx2" / "phy80211").mkdir(parents=True)
    rows = [iface("docker0", "172.17.0.1"), iface("eth0", "10.0.0.2"),
            iface("wlx2"), iface("wlo1", "192.168.1.23")]
    assert wifi_address(rows, tmp_path) == "192.168.1.23"
    assert wifi_address(rows, tmp_path, "eth0") == "10.0.0.2"
    with pytest.raises(ValueError, match="IPv4"):
        wifi_address(rows[:-1], tmp_path)
    rows[2] = iface("wlx2", "192.168.2.34")
    with pytest.raises(ValueError, match="LAB_WIFI_INTERFACE"):
        wifi_address(rows, tmp_path)
    assert wifi_address(rows, tmp_path, "wlx2") == "192.168.2.34"
