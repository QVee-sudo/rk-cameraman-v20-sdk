"""加载工作站连接板端控制进程的本地配置。"""
from dataclasses import dataclass
from os import fsdecode
from pathlib import Path, PurePosixPath
import re
from urllib.parse import urlsplit

import yaml


@dataclass(frozen=True)
class Connection:
    transport: str
    device: str | None = None
    bundle: str | None = None
    python: str = "python3"
    cpu: int | None = None
    port: int | None = None
    command: tuple[str, ...] = ()


def adb_device(endpoint):
    url = urlsplit(endpoint)
    if (url.scheme != "adb" or url.username or not url.hostname or url.path or url.query or url.fragment
            or not url.port or re.fullmatch(r"[A-Za-z0-9.-]+", url.hostname) is None):
        raise ValueError("Expected adb://HOST:PORT")
    return f"{url.hostname}:{url.port}"


def load_connection(endpoint):
    value = fsdecode(endpoint)
    if value == "loopback":
        return Connection("loopback")
    if value.startswith("adb://"):
        return Connection("adb", device=adb_device(value))
    path = Path(value).expanduser()
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot read HIL YAML configuration at {path}") from error
    if not isinstance(config, dict):
        raise ValueError("HIL configuration must be a YAML mapping")

    transport = config.get("transport")
    common = {"device", "bundle", "python", "cpu"}
    allowed = {"adb": common, "ssh": common | {"port"}, "loopback": set(), "stdio": {"command"}}
    if not isinstance(transport, str) or transport not in allowed:
        raise ValueError("HIL transport must be adb, ssh, loopback or stdio")
    if config.keys() - ({"transport"} | allowed[transport]):
        raise ValueError(f"Unknown HIL configuration key for {transport}")

    if transport == "loopback":
        return Connection(transport)
    if transport == "stdio":
        command = config.get("command")
        if (not isinstance(command, list) or not command or not command[0]
                or any(not isinstance(arg, str) or "\0" in arg for arg in command)):
            raise ValueError("HIL stdio command must be a nonempty list of strings")
        return Connection(transport, command=tuple(command))

    device = config.get("device")
    pattern = r"[A-Za-z0-9][A-Za-z0-9_.:-]*" if transport == "adb" else r"[A-Za-z0-9_][A-Za-z0-9_.@:-]*"
    if not isinstance(device, str) or re.fullmatch(pattern, device) is None:
        raise ValueError(f"HIL {transport} device must be a device selector or host")
    bundle = config.get("bundle")
    if bundle is not None and (not isinstance(bundle, str) or not PurePosixPath(bundle).is_absolute()
                               or ":" in bundle or "\0" in bundle):
        raise ValueError("HIL bundle must be an absolute board path without colons")
    python = config.get("python", "python3")
    if not isinstance(python, str) or not python.strip() or python.startswith("-") or "\0" in python:
        raise ValueError("HIL python must name a board Python executable")
    cpu, port = config.get("cpu"), config.get("port")
    if cpu is not None and (type(cpu) is not int or cpu < 0):
        raise ValueError("HIL cpu must be a nonnegative core index")
    if port is not None and (type(port) is not int or not 1 <= port <= 65535):
        raise ValueError("HIL ssh port must be between 1 and 65535")
    return Connection(transport, device=device, bundle=bundle, python=python, cpu=cpu, port=port)
