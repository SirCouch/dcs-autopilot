"""Always-on-top proof that the current controls were acknowledged by DCS."""

from __future__ import annotations

import argparse
import socket
import time
from typing import Any

try:
    import tkinter as tk
except ModuleNotFoundError:  # pragma: no cover - headless Python without Tk
    tk = None  # type: ignore[assignment]

from .authority import AuthorityPacketError, finite_number, parse_authority_packet

DEFAULT_PORT = 34392
STALE_AFTER_S = 1.2


def render_overlay(
    payload: dict[str, Any] | None,
    *,
    age_s: float,
) -> tuple[str, str, list[str]]:
    if payload is None or age_s > STALE_AFTER_S:
        return (
            "AI PILOT STATUS: OFFLINE",
            "#9aa0a6",
            [
                "NO AI FLIGHT INPUTS CAN BE CONFIRMED",
                "No fresh authority heartbeat",
                "Proof source: DCS Lua control bridge",
            ],
        )

    if payload.get("dcs_acknowledged") is True:
        title = "AI PILOT ACTIVE - FLYING THE AIRCRAFT"
        color = "#39ff88"
        authority_line = "DCS CONFIRMED: AI FLIGHT INPUTS ARE BEING APPLIED"
    elif payload.get("armed") is True:
        title = "AI PILOT ARMED - WAITING FOR DCS"
        color = "#ffd166"
        authority_line = "ARMED, BUT DCS HAS NOT CONFIRMED AI INPUTS"
    else:
        title = "AI PILOT DISARMED - YOU ARE FLYING"
        color = "#ff5c6c"
        authority_line = "NO AI FLIGHT INPUTS ARE BEING APPLIED"

    telemetry = payload.get("telemetry")
    telemetry = telemetry if isinstance(telemetry, dict) else {}
    directive = payload.get("directive")
    directive = directive if isinstance(directive, dict) else {}
    command = payload.get("command")
    command = command if isinstance(command, dict) else {}
    ack = payload.get("dcs_ack")
    ack = ack if isinstance(ack, dict) else {}
    mission = payload.get("mission")
    mission = mission if isinstance(mission, dict) else {}
    profile = payload.get("profile")
    profile = profile if isinstance(profile, dict) else {}

    phase = profile.get("control_stage") or mission.get("phase") or "NO PROFILE"
    aircraft = payload.get("aircraft") or "NO AIRCRAFT"
    lines = [authority_line, f"{aircraft}  |  {phase}"]
    lines.append(
        "HDG {actual:05.1f} > {target:05.1f}   ALT {alt:,.0f} > {target_alt:,.0f}   "
        "IAS {ias:.0f} > {target_ias:.0f}".format(
            actual=finite_number(telemetry.get("heading_deg")),
            target=finite_number(directive.get("heading_deg")),
            alt=finite_number(telemetry.get("altitude_ft_msl")),
            target_alt=finite_number(directive.get("altitude_ft")),
            ias=finite_number(telemetry.get("airspeed_kts")),
            target_ias=finite_number(directive.get("airspeed_kts")),
        )
    )
    lines.append(
        "AI AXES  P {pitch:+.2f}  R {roll:+.2f}  Y {rudder:+.2f}  T {throttle:.2f}".format(
            pitch=finite_number(command.get("pitch")),
            roll=finite_number(command.get("roll")),
            rudder=finite_number(command.get("rudder")),
            throttle=finite_number(command.get("throttle")),
        )
    )
    sequence = ack.get("sequence")
    sequence_text = "--" if sequence is None else str(sequence)
    lines.append(
        f"DCS ACK #{sequence_text}  |  session ...{payload.get('session_suffix', '--')}  "
        f"|  gear {command.get('gear_down')}  brake {bool(command.get('wheel_brake'))}"
    )
    if payload.get("dcs_acknowledged") is not True:
        reason = payload.get("last_error") or payload.get("last_disarm_reason")
        if reason:
            lines.append(f"Reason: {reason}")
    lines.append("Authority proof: command applied inside the DCS Lua bridge")
    return title, color, lines


class AuthorityOverlay:
    def __init__(self, *, host: str = "127.0.0.1", port: int = DEFAULT_PORT) -> None:
        if tk is None:
            raise RuntimeError("tkinter is required to display the authority overlay")
        self.root = tk.Tk()
        self.root.title("DCS AI Pilot Authority")
        self.root.configure(bg="#0b0f14")
        self.root.attributes("-topmost", True)
        self.root.attributes("-alpha", 0.95)
        self.root.overrideredirect(True)
        self.root.geometry("650x230+24+24")
        self.root.bind("<Escape>", lambda _event: self.close())
        self.root.bind("<Button-3>", lambda _event: self.close())

        self.panel = tk.Frame(
            self.root,
            bg="#0b0f14",
            highlightbackground="#9aa0a6",
            highlightcolor="#9aa0a6",
            highlightthickness=4,
        )
        self.panel.pack(fill="both", expand=True)

        self.title_label = tk.Label(
            self.panel,
            text="AI PILOT STATUS: OFFLINE",
            bg="#0b0f14",
            fg="#9aa0a6",
            font=("Segoe UI", 18, "bold"),
            anchor="w",
        )
        self.title_label.pack(fill="x", padx=14, pady=(10, 3))
        self.detail_label = tk.Label(
            self.panel,
            text="",
            bg="#0b0f14",
            fg="#eef3f8",
            font=("Consolas", 10, "bold"),
            justify="left",
            anchor="nw",
        )
        self.detail_label.pack(fill="both", expand=True, padx=14, pady=(0, 10))

        self._drag_x = 0
        self._drag_y = 0
        for widget in (self.root, self.panel, self.title_label, self.detail_label):
            widget.bind("<ButtonPress-1>", self._drag_start)
            widget.bind("<B1-Motion>", self._drag_move)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.latest: dict[str, Any] | None = None
        self.received_at = 0.0
        self.last_lifted_at = 0.0
        self._closed = False

    def _drag_start(self, event: tk.Event[tk.Misc]) -> None:
        self._drag_x = int(event.x_root) - self.root.winfo_x()
        self._drag_y = int(event.y_root) - self.root.winfo_y()

    def _drag_move(self, event: tk.Event[tk.Misc]) -> None:
        x = int(event.x_root) - self._drag_x
        y = int(event.y_root) - self._drag_y
        self.root.geometry(f"+{x}+{y}")

    def poll(self) -> None:
        if self._closed:
            return
        for _ in range(32):
            try:
                datagram, _address = self.sock.recvfrom(65_535)
            except BlockingIOError:
                break
            try:
                self.latest = parse_authority_packet(datagram)
            except AuthorityPacketError:
                continue
            self.received_at = time.monotonic()
        now = time.monotonic()
        age = float("inf") if self.received_at == 0.0 else now - self.received_at
        title, color, lines = render_overlay(self.latest, age_s=age)
        background = {
            "#39ff88": "#062a18",
            "#ffd166": "#2b2308",
            "#ff5c6c": "#2b0d12",
            "#9aa0a6": "#11161d",
        }.get(color, "#0b0f14")
        self.root.configure(bg=background)
        self.panel.configure(
            bg=background,
            highlightbackground=color,
            highlightcolor=color,
        )
        self.title_label.configure(text=title, fg=color, bg=background)
        self.detail_label.configure(text="\n".join(lines), bg=background)
        if now - self.last_lifted_at >= 1.0:
            self.root.attributes("-topmost", True)
            self.root.lift()
            self.last_lifted_at = now
        self.root.after(50, self.poll)

    def run(self) -> None:
        self.poll()
        self.root.mainloop()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self.sock.close()
        self.root.destroy()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Show DCS-acknowledged AI control authority.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = parser.parse_args(argv)
    tcl_errors: tuple[type[BaseException], ...] = (
        (OSError, RuntimeError) if tk is None else (OSError, RuntimeError, tk.TclError)
    )
    try:
        AuthorityOverlay(host=args.host, port=args.port).run()
    except tcl_errors as exc:
        parser.error(str(exc))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
