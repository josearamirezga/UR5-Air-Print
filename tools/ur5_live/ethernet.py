"""Connection and cell settings for the standalone Windows operator."""
import ipaddress
import json
import os
from pathlib import Path

PC = "192.168.10.1"
ROBOT = "192.168.10.2"

def pref_file():
    return Path(os.getenv("LOCALAPPDATA", str(Path.home()))) / "UR5 Air Print" / "airprint.json"

def preferences():
    try:
        path = pref_file()
        if path.exists():
            return json.loads(path.read_text(encoding="utf-8"))
        old = json.loads(path.with_name("operator.json").read_text(encoding="utf-8"))
        return {key: old[key] for key in ("setup", "units", "host", "robot") if key in old}
    except (OSError, ValueError):
        return {}

def remember(**changes):
    path = pref_file()
    path.parent.mkdir(parents=True, exist_ok=True)
    data = preferences()
    data.update(changes)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, indent=2), encoding="utf-8")
    temp.replace(path)

def address(value):
    ip = ipaddress.IPv4Address(value.strip())
    if ip.is_multicast or ip.is_unspecified or str(ip) == "255.255.255.255":
        raise ValueError("Enter a unicast IPv4 address for the Ethernet adapter.")
    return str(ip)
