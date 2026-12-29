"""A local landing button backed by the same guarded session as MCP."""

from __future__ import annotations

from typing import Any

try:
    import tkinter as tk
    from tkinter import ttk
except ModuleNotFoundError:  # pragma: no cover - headless Python without Tk
    tk = None  # type: ignore[assignment]
    ttk = None  # type: ignore[assignment]

from .config import runtime_config_from_environment
from .session import ARM_CONFIRMATION, FlightSession, FlightSessionError


def landing_enabled(status: dict[str, Any], confirmation: str) -> bool:
    """The session rechecks all arming gates when the button is pressed."""

    return bool(
        confirmation == ARM_CONFIRMATION
        and status.get("running")
        and not status.get("armed")
        and status.get("telemetry_fresh")
        and status.get("mission_state_fresh")
        and "F-16" in (status.get("aircraft") or "").upper()
        and (status.get("simulation_timing") or {}).get("compatible_with_control")
    )


class LandingPanel:
    def __init__(self, session: FlightSession | None = None) -> None:
        if tk is None or ttk is None:
            raise RuntimeError("tkinter is required to open the landing panel")
        self.session = session or FlightSession(config=runtime_config_from_environment())
        self.root = tk.Tk()
        self.root.title("DCS AI Pilot — Airport landing")
        self.root.geometry("660x510")
        self.root.minsize(620, 480)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self._closed = False
        self._status: dict[str, Any] = {}

        panel = ttk.Frame(self.root, padding=24)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        ttk.Label(panel, text="F-16 airport landing", font=("Segoe UI", 21, "bold")).grid(
            row=0, column=0, columnspan=2, sticky="w"
        )
        ttk.Label(panel, text="Recover to a live runway and fly the overhead pattern.").grid(
            row=1, column=0, columnspan=2, sticky="w", pady=(4, 16)
        )
        self.authority = ttk.Label(panel, text="DISARMED", font=("Segoe UI", 13, "bold"))
        self.authority.grid(row=2, column=0, columnspan=2, sticky="w")
        self.flight = ttk.Label(panel, text="Waiting for DCS…", wraplength=590)
        self.flight.grid(row=3, column=0, columnspan=2, sticky="w", pady=(6, 14))

        self.airport = tk.StringVar()
        self.runway = tk.StringVar()
        self.side = tk.StringVar(value="left")
        self.confirmation = tk.StringVar()
        ttk.Label(panel, text="Airport").grid(row=4, column=0, sticky="w", padx=(0, 16))
        self.airport_box = ttk.Combobox(panel, textvariable=self.airport)
        self.airport_box.grid(row=4, column=1, sticky="ew", pady=4)
        ttk.Label(panel, text="Runway").grid(row=5, column=0, sticky="w")
        self.runway_box = ttk.Combobox(panel, textvariable=self.runway)
        self.runway_box.grid(row=5, column=1, sticky="ew", pady=4)
        ttk.Label(panel, text="Traffic side").grid(row=6, column=0, sticky="w")
        ttk.Combobox(
            panel, textvariable=self.side, values=("left", "right"), state="readonly"
        ).grid(row=6, column=1, sticky="ew", pady=4)
        self.nearest = ttk.Label(
            panel, text="Leave airport and runway blank to use the nearest runway.", wraplength=590
        )
        self.nearest.grid(row=7, column=0, columnspan=2, sticky="w", pady=(8, 12))
        ttk.Label(panel, text=f"Type {ARM_CONFIRMATION} for this landing:").grid(
            row=8, column=0, columnspan=2, sticky="w"
        )
        ttk.Entry(panel, textvariable=self.confirmation).grid(
            row=9, column=0, columnspan=2, sticky="ew", pady=(5, 12)
        )
        buttons = ttk.Frame(panel)
        buttons.grid(row=10, column=0, columnspan=2, sticky="ew")
        self.land_button = ttk.Button(buttons, text="Land at airport", command=self.land)
        self.land_button.pack(side="left")
        ttk.Button(buttons, text="Disarm — take control", command=self.disarm).pack(
            side="left", padx=8
        )
        ttk.Button(buttons, text="Reconnect", command=self.connect).pack(side="right")
        self.message = ttk.Label(panel, text="", wraplength=590)
        self.message.grid(row=11, column=0, columnspan=2, sticky="w", pady=(14, 0))

    def connect(self) -> None:
        try:
            self.session.start()
            self.message.configure(text="Connected. Waiting for fresh flight and runway data.")
        except (OSError, ValueError) as exc:
            self.message.configure(
                text=f"Cannot connect: {exc}. Close any other AI Pilot controller and reconnect."
            )

    def land(self) -> None:
        confirmation = self.confirmation.get()
        self.confirmation.set("")
        self.land_button.state(["disabled"])
        try:
            status = self.session.land_at_airport(
                confirmation,
                self.airport.get().strip(),
                self.runway.get().strip(),
                self.side.get(),
            )
            selected = status["overhead_recovery"]["reference"]["runway_selection"]["runway"]
            self.message.configure(text=f"Landing started: {selected['name']}")
        except (FlightSessionError, OSError, ValueError) as exc:
            self.message.configure(text=f"Landing did not start: {exc}")

    def disarm(self) -> None:
        self.confirmation.set("")
        self.session.disarm("pilot pressed the landing-panel disarm button")
        self.message.configure(text="Disarmed. You have control.")

    def poll(self) -> None:
        if self._closed:
            return
        status = self.session.status()
        self._status = status
        if status["dcs_control_acknowledged"]:
            title, color = "DCS CONFIRMED — AI PILOT ACTIVE", "#087532"
        elif status["armed"]:
            title, color = "ARMED — WAITING FOR DCS ACKNOWLEDGEMENT", "#8a5700"
        else:
            title, color = "DISARMED — YOU HAVE CONTROL", "#ab2430"
        self.authority.configure(text=title, foreground=color)
        telemetry = status.get("telemetry") or {}
        recovery = status.get("overhead_recovery") or {}
        guidance = recovery.get("guidance") or {}
        self.flight.configure(text=(
            f"{status.get('aircraft') or 'No aircraft'}  ·  "
            f"{telemetry.get('altitude_ft_agl', '—')} ft AGL  ·  "
            f"{telemetry.get('airspeed_kts', '—')} kt\n"
            f"{guidance.get('control_stage', 'Ready to prepare a landing')}"
        ))
        catalog = (status.get("navigation") or {}).get("live_runway_catalog") or {}
        rows = catalog.get("runways") or []
        self.airport_box.configure(values=sorted({row["runway"]["airbase"] for row in rows}))
        selected_airport = self.airport.get().strip().casefold()
        self.runway_box.configure(values=sorted({
            row["runway"]["designator"] for row in rows
            if not selected_airport or row["runway"]["airbase"].casefold() == selected_airport
        }))
        if rows and catalog.get("fresh"):
            first = rows[0]
            self.nearest.configure(text=(
                f"Nearest: {first['runway']['name']} — "
                f"{first['distance_to_threshold_nm']:.1f} NM. "
                "Leave both fields blank to select automatically."
            ))
        else:
            self.nearest.configure(text="Waiting for the live DCS runway catalogue.")
        enabled = landing_enabled(status, self.confirmation.get())
        self.land_button.state(["!disabled"] if enabled else ["disabled"])
        if not status["armed"] and status.get("last_error"):
            self.message.configure(text=status["last_error"])
        elif not status["armed"] and status.get("last_disarm_reason") not in {
            None, "control has not been armed"
        }:
            self.message.configure(text=status["last_disarm_reason"])
        self.root.after(200, self.poll)

    def run(self) -> None:
        self.connect()
        self.poll()
        try:
            self.root.mainloop()
        finally:
            self.close()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self.session.stop()
        finally:
            self.root.destroy()


def main() -> int:
    panel_errors: tuple[type[BaseException], ...] = (
        (OSError, ValueError, RuntimeError)
        if tk is None
        else (OSError, ValueError, RuntimeError, tk.TclError)
    )
    try:
        LandingPanel().run()
    except panel_errors as exc:
        print(f"Cannot open the landing panel: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
