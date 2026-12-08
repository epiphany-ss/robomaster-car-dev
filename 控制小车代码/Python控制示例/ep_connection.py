"""EP 的 Windows IPv4 绑定。"""

from ipaddress import IPv4Address
import socket
import subprocess

RNDIS_ADDRESS = "192.168.42.3"


def wlan_address():
    script = (
        "$adapters=Get-NetAdapter -Physical | Where-Object "
        "{ $_.Status -eq 'Up' -and $_.NdisPhysicalMedium -in 1,9 }; "
        "foreach ($a in $adapters) { Get-NetIPAddress -InterfaceIndex $a.InterfaceIndex "
        "-AddressFamily IPv4 -ErrorAction SilentlyContinue | "
        "Where-Object { $_.AddressState -eq 'Preferred' } | Select-Object -ExpandProperty IPAddress }"
    )
    result = subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", script],
        stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=8,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )
    addresses = set()
    for entry in result.stdout.splitlines():
        try:
            address = IPv4Address(entry.strip())
        except ValueError:
            continue
        if not address.is_link_local:
            addresses.add(address)
    if len(addresses) != 1:
        raise RuntimeError("无法唯一确定 WLAN 地址，请用 --local-ip 指定电脑热点网卡的 IPv4。")
    return str(addresses.pop())


def connection_address(mode, local_ip):
    if mode != "rndis":
        return str(local_ip) if local_ip else wlan_address()
    if local_ip is not None and str(local_ip) != RNDIS_ADDRESS:
        raise RuntimeError("RoboMaster USB RNDIS 的电脑端 IPv4 应设为 " + RNDIS_ADDRESS)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind((RNDIS_ADDRESS, 0))
    except OSError as exc:
        raise RuntimeError("未找到 IPv4 为 192.168.42.3 的 USB 网卡，请检查 EP 数据线和 RNDIS 网卡配置。") from exc
    return RNDIS_ADDRESS
