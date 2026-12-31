"""Wheeled deployment settings. No network or private endpoints are defaulted."""

from ipaddress import IPv4Address
import json, os
from pathlib import Path


def wheeled():
    path = Path(os.environ.get("XSQUARE_SITE", "wheeled.local.json"))
    cfg = json.loads(path.read_text())
    if cfg.get("profile") != "wheeled":
        raise ValueError("Expected wheeled profile")
    for key in ("robot_ip", "leader_ip"):
        addr = IPv4Address(cfg[key])
        if addr.is_unspecified or addr.is_multicast:
            raise ValueError("Invalid interface")
    if not cfg.get("target") or "REPLACE" in cfg["target"]:
        raise ValueError("Set the exact bound robot identifier")
    return cfg


def console_path():
    return (
        Path(
            os.environ.get(
                "XSQUARE_CONSOLE", str(Path.home() / "xsquare-robot-console")
            )
        )
        .expanduser()
        .resolve()
    )
