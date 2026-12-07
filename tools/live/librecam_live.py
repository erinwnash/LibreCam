"""Drive an open LibreCam window from Python: the live connection's client.

Turn the connection on in the window (Scripts > Live Connection), then:

    import librecam_live
    lc = librecam_live.connect()
    print(lc.call("app.status"))
    lc.call("solve")
    lc.wait_idle()
    print(lc.call("health"))

Every method the window offers is listed by ``lc.call("methods")``. The calls act on the project that is open, as
the menus do, so the person sees each change and can undo it. Standard library only; Python 3.9 or later.
"""
from __future__ import annotations

import json
import os
import socket
import sys
import time
from pathlib import Path
from typing import Any

__all__ = ["LiveError", "LiveConnection", "connection_file", "connect"]


class LiveError(RuntimeError):
    """The window refused a call, or there is no window to call."""

    def __init__(self, message: str, code: int | None = None):
        super().__init__(message)
        self.code = code


def connection_file() -> Path:
    """Where the window writes its connection file (Qt's AppConfigLocation for LibreCam)."""
    override = os.environ.get("LIBRECAM_LIVE_FILE")
    if override:
        return Path(override)
    name = "live-connection.json"
    if sys.platform.startswith("win"):
        base = Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData" / "Local"))
        return base / "LibreCam" / "LibreCam" / name
    if sys.platform == "darwin":
        return Path.home() / "Library" / "Preferences" / "LibreCam" / name
    base = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return base / "LibreCam" / "LibreCam" / name


class LiveConnection:
    """One connection to the window. Not thread safe: one call at a time."""

    def __init__(self, port: int, token: str, timeout: float = 600.0):
        self._sock = socket.create_connection(("127.0.0.1", port), timeout=timeout)
        self._reader = self._sock.makefile("r", encoding="utf-8", newline="\n")
        self._next = 0
        self.call("hello", token=token)

    def close(self) -> None:
        try:
            self._reader.close()
        finally:
            self._sock.close()

    def __enter__(self) -> "LiveConnection":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def call(self, method: str, **params: Any) -> Any:
        """Calls a method; returns its result or raises LiveError with the window's reason."""
        self._next += 1
        request = {"jsonrpc": "2.0", "id": self._next, "method": method, "params": params}
        self._sock.sendall((json.dumps(request) + "\n").encode("utf-8"))
        line = self._reader.readline()
        if not line:
            raise LiveError("the window closed the connection")
        answer = json.loads(line)
        if "error" in answer:
            err = answer["error"]
            raise LiveError(err.get("message", "error"), err.get("code"))
        return answer.get("result")

    def wait_idle(self, poll: float = 0.5, timeout: float | None = None) -> dict:
        """Waits until the window's running step (a track, a solve) is done; returns the final status."""
        start = time.monotonic()
        while True:
            status = self.call("app.status")
            if not status.get("busy"):
                return status
            if timeout is not None and time.monotonic() - start > timeout:
                raise LiveError("the step is still running")
            time.sleep(poll)


def connect(timeout: float = 600.0) -> LiveConnection:
    """Connects to the window whose connection file is there; LiveError when the connection is off."""
    path = connection_file()
    try:
        info = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise LiveError(
            f"no live connection: turn it on in LibreCam (Scripts > Live Connection); looked for {path}"
        ) from None
    try:
        return LiveConnection(int(info["port"]), str(info["token"]), timeout=timeout)
    except OSError as e:
        raise LiveError(f"the window at port {info.get('port')} did not answer ({e}); is LibreCam still open?") from e


if __name__ == "__main__":
    with connect() as lc:
        print(json.dumps(lc.call("app.status"), indent=2))
