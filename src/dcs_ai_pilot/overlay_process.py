"""Lifecycle support for the cockpit-visible control-authority overlay."""

from __future__ import annotations

import os
import socket
import subprocess
import sys
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

FALSE_VALUES = {"0", "false", "no", "off"}


def overlay_autostart_enabled(environment: Mapping[str, str] | None = None) -> bool:
    """Return whether the MCP server should supervise the visible overlay."""

    values = os.environ if environment is None else environment
    raw = values.get("DCS_AI_PILOT_AUTO_OVERLAY", "1")
    return raw.strip().lower() not in FALSE_VALUES


def udp_port_available(host: str, port: int) -> bool:
    """Probe whether a local UDP listener can bind the authority-overlay port."""

    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.bind((host, port))
    except OSError:
        return False
    finally:
        probe.close()
    return True


def overlay_python_executable(executable: str | Path | None = None) -> Path:
    """Prefer pythonw on Windows so the overlay does not create a console."""

    selected = Path(executable or sys.executable)
    if os.name == "nt":
        pythonw = selected.with_name("pythonw.exe")
        if pythonw.is_file():
            return pythonw
    return selected


class OverlaySupervisor:
    """Start one visible overlay and stop only the process we own."""

    def __init__(
        self,
        *,
        host: str,
        port: int,
        enabled: bool = True,
        executable: str | Path | None = None,
        port_available: Callable[[str, int], bool] = udp_port_available,
        popen: Callable[..., Any] = subprocess.Popen,
    ) -> None:
        self.host = host
        self.port = port
        self.enabled = enabled
        self.executable = overlay_python_executable(executable)
        self._port_available = port_available
        self._popen = popen
        self._process: Any | None = None
        self._external_listener = False
        self._error: str | None = None

    def ensure_running(self) -> dict[str, Any]:
        if not self.enabled:
            return self.status()
        if self._process is not None and self._process.poll() is None:
            return self.status()

        self._process = None
        self._external_listener = False
        self._error = None
        if not self._port_available(self.host, self.port):
            # Respect an overlay the user started manually. We do not own it and
            # therefore must not terminate it when the MCP session ends.
            self._external_listener = True
            return self.status()

        command = [
            str(self.executable),
            "-m",
            "dcs_ai_pilot.overlay",
            "--host",
            self.host,
            "--port",
            str(self.port),
        ]
        creationflags = 0
        if os.name == "nt":
            creationflags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        try:
            self._process = self._popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                close_fds=True,
                creationflags=creationflags,
            )
        except OSError as exc:
            self._error = f"could not start authority overlay: {exc}"
        return self.status()

    def status(self) -> dict[str, Any]:
        process_running = self._process is not None and self._process.poll() is None
        if not self.enabled:
            state = "disabled"
        elif process_running:
            state = "running"
        elif self._external_listener:
            state = "external_listener"
        elif self._error:
            state = "failed"
        else:
            state = "not_started"
        return {
            "enabled": self.enabled,
            "state": state,
            "host": self.host,
            "port": self.port,
            "pid": self._process.pid if process_running else None,
            "error": self._error,
        }

    def close(self) -> None:
        process = self._process
        self._process = None
        if process is None or process.poll() is not None:
            return
        try:
            process.terminate()
            process.wait(timeout=1.0)
        except (OSError, subprocess.TimeoutExpired):
            # The process is only a display. Never let cleanup interfere with
            # the controller's mandatory disarm path.
            pass
