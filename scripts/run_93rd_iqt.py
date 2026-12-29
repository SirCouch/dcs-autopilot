"""Standalone one-off 93rd IQT (93rd-iqt-1.5.miz) F-16C autopilot runner.

Restricted to closed single-player DCS World testing of 93rd IQT/MQT
qualification missions per AGENTS.md. Runs in shadow mode by default; live
control requires ``--arm --confirmation "ARM DCS AI PILOT IQT"``.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import secrets
import socket
import sys
import threading
import time
from dataclasses import replace
from datetime import UTC, datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = PROJECT_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from dcs_ai_pilot.config import RuntimeConfig  # noqa: E402
from dcs_ai_pilot.installer import resolve_variants  # noqa: E402
from dcs_ai_pilot.iqt.cockpit import (  # noqa: E402
    F16AvionicsState,
    encode_iqt_command,
    parse_avionics_from_datagram,
)
from dcs_ai_pilot.iqt.director import ALL_IQT_PHASES, IqtDirector  # noqa: E402
from dcs_ai_pilot.iqt.feed import IqtMissionFeed, switch_iqt_slot  # noqa: E402
from dcs_ai_pilot.iqt.mission_data import (  # noqa: E402
    DEFAULT_IQT_MIZ,
    IQT_FLAG_LABELS,
    load_iqt_mission,
)
from dcs_ai_pilot.mission import merged_catalog  # noqa: E402
from dcs_ai_pilot.mission_log import MissionLogSource  # noqa: E402
from dcs_ai_pilot.models import AxisCommand, StoreItem  # noqa: E402
from dcs_ai_pilot.practice import PracticeClient, PracticeError  # noqa: E402
from dcs_ai_pilot.protocol import PacketError, parse_telemetry  # noqa: E402
from dcs_ai_pilot.taxi import latest_airfield_surface  # noqa: E402

IQT_ARM_CONFIRMATION = "ARM DCS AI PILOT IQT"
OPT_IN_SENTINEL_REL = Path("Config") / "dcs_ai_pilot_iqt_combat.enabled"


def _set_opt_in(variants: list[str], enable: bool) -> int:
    saved_games = Path.home() / "Saved Games"
    targets = resolve_variants(saved_games, variants)
    for variant in targets:
        sentinel = variant / OPT_IN_SENTINEL_REL
        if enable:
            sentinel.parent.mkdir(parents=True, exist_ok=True)
            sentinel.write_text(
                "Closed-test opt-in for 93rd IQT/MQT offline DCS testing only.\n",
                encoding="utf-8",
            )
            print(f"Enabled IQT closed-test combat bridge opt-in: {sentinel}")
        else:
            if sentinel.exists():
                sentinel.unlink()
                print(f"Removed IQT combat bridge opt-in: {sentinel}")
            else:
                print(f"Opt-in sentinel already absent: {sentinel}")
    print("Restart DCS World after changing the opt-in sentinel or updating Lua scripts.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "One-off 93rd TFS IQT (93rd-iqt-1.5.miz) F-16C autopilot runner (shadow by default)."
        )
    )
    parser.add_argument(
        "--miz", type=Path, default=DEFAULT_IQT_MIZ, help="Path to 93rd-iqt-1.5.miz"
    )
    parser.add_argument("--sortie", choices=("1", "2", "both"), default="both")
    parser.add_argument("--start-phase", choices=ALL_IQT_PHASES, default=None)
    parser.add_argument("--log", type=Path, default=None, help="Optional explicit dcs.log path")
    parser.add_argument(
        "--auto-reslot",
        action="store_true",
        help="Automatically switch slot from IQT-1 to IQT-2 via practice hook v4",
    )
    parser.add_argument(
        "--resume-before",
        action="store_true",
        help="Unpause DCS via practice hook when starting and pause on exit",
    )
    parser.add_argument(
        "--duration", type=float, default=3600.0, help="Maximum run duration in seconds"
    )
    parser.add_argument(
        "--arm", action="store_true", help="Apply live flight & combat cockpit controls"
    )
    parser.add_argument(
        "--confirmation", default="", help=f"Exact confirmation phrase: {IQT_ARM_CONFIRMATION!r}"
    )
    parser.add_argument(
        "--enable-iqt-opt-in",
        action="store_true",
        help="Create local DCS Config opt-in sentinel and exit",
    )
    parser.add_argument(
        "--disable-iqt-opt-in",
        action="store_true",
        help="Remove local DCS Config opt-in sentinel and exit",
    )
    parser.add_argument(
        "--variant", action="append", default=[], help="DCS Saved Games variant (e.g. DCS.openbeta)"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.enable_iqt_opt_in:
        return _set_opt_in(args.variant, True)
    if args.disable_iqt_opt_in:
        return _set_opt_in(args.variant, False)

    if args.arm and args.confirmation != IQT_ARM_CONFIRMATION:
        print(
            f"Refusing to arm: exact confirmation phrase {IQT_ARM_CONFIRMATION!r} is required.",
            file=sys.stderr,
        )
        return 2

    spec = load_iqt_mission(args.miz)
    cfg = RuntimeConfig()
    mission_log = MissionLogSource([args.log] if args.log else None)
    iqt_feed = IqtMissionFeed(args.log)

    stamp = datetime.now(UTC).strftime("%Y%m%d_%H%M%S")
    trace_path = PROJECT_ROOT / "logs" / f"iqt_run_{stamp}.ndjson"
    trace_path.parent.mkdir(parents=True, exist_ok=True)

    session_id = secrets.token_hex(8)
    sequence = 0
    latest_avionics: F16AvionicsState | None = None
    latest_stores: tuple[StoreItem, ...] | None = None
    latest_mission = None
    latest_snapshot = None
    director: IqtDirector | None = None
    prev_model_time: float | None = None
    last_print_at = 0.0
    started_at = time.monotonic()
    reslot_requested = False

    # Poll dcs.log on a background daemon thread at 2 Hz so disk I/O never stalls
    # the 100 Hz real-time UDP control loop (0.25s bridge command TTL).
    stop_poller = threading.Event()
    feed_lock = threading.Lock()
    # Initial synchronous poll once before entering UDP loop so surface map / runways are ready.
    latest_mission = mission_log.poll()
    latest_snapshot = iqt_feed.poll()

    def _poll_logs_loop() -> None:
        nonlocal latest_mission, latest_snapshot
        while not stop_poller.is_set():
            polled_m = mission_log.poll()
            polled_s = iqt_feed.poll()
            with feed_lock:
                if polled_m is not None:
                    latest_mission = polled_m
                if polled_s is not None:
                    latest_snapshot = polled_s
            stop_poller.wait(0.45)

    poller_thread = threading.Thread(target=_poll_logs_loop, name="iqt-log-poller", daemon=True)
    poller_thread.start()

    if args.resume_before:
        try:
            pc = PracticeClient(timeout_s=3.0)
            st = pc.request()
            target_unit = spec.iqt2_unit_id if args.sortie == "2" else spec.iqt1_unit_id
            if not st.get("aircraft_present") or st.get("player_unit") != target_unit:
                print(
                    f"Selecting sortie slot unit {target_unit} "
                    f"(currently unit={st.get('player_unit')!r}, "
                    f"present={st.get('aircraft_present')})..."
                )
                switch_iqt_slot(target_unit)
                deadline = time.monotonic() + 20.0
                while time.monotonic() < deadline:
                    time.sleep(0.5)
                    try:
                        st = pc.request()
                    except PracticeError:
                        continue
                    if st.get("aircraft_present") and st.get("player_unit") == target_unit:
                        break
                print(
                    f"Slot check: unit={st.get('player_unit')!r} "
                    f"present={st.get('aircraft_present')} "
                    f"paused={st.get('paused')}"
                )
            if st.get("paused"):
                pc.request("resume")
                print("Unpaused DCS via practice hook.")
        except PracticeError as exc:
            print(f"Warning: could not select/unpause DCS ({exc})")

    mode_label = "ARMED (DCSAI/5)" if args.arm else "SHADOW (read-only)"
    print(f"93rd IQT Autopilot [{mode_label}] | mission={args.miz} | sortie={args.sortie}")
    print(f"Trace log: {trace_path}")
    print("Waiting for F-16C_50 telemetry on 127.0.0.1:34390...")

    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
        trace_path.open("a", encoding="utf-8") as trace_file,
    ):
        receiver.bind((cfg.host, cfg.telemetry_port))
        receiver.settimeout(0.2)

        def send_packet(cmd: AxisCommand, model_time: float, armed: bool) -> None:
            nonlocal sequence
            sequence += 1
            packet = encode_iqt_command(
                cmd,
                session_id=session_id,
                sequence=sequence,
                model_time=model_time,
                expires_model_time=model_time + cfg.command_ttl_s,
                armed=armed,
            )
            sender.sendto(packet, (cfg.host, cfg.command_port))

        try:
            while time.monotonic() - started_at < args.duration:
                try:
                    datagram, _ = receiver.recvfrom(65535)
                except TimeoutError:
                    continue

                # Drain any queued UDP packets so we ALWAYS act on the freshest model_time
                # (prevents OS socket backlog from ever exceeding the 0.25s bridge TTL).
                batch = [datagram]
                receiver.setblocking(False)
                try:
                    while len(batch) < 128:
                        try:
                            more, _ = receiver.recvfrom(65535)
                            batch.append(more)
                        except BlockingIOError:
                            break
                finally:
                    receiver.settimeout(0.2)

                telemetry = None
                for pkt in batch:
                    av = parse_avionics_from_datagram(pkt)
                    if av is not None:
                        latest_avionics = av
                    try:
                        parsed = parse_telemetry(pkt)
                    except PacketError:
                        continue
                    if parsed.stores is not None:
                        latest_stores = parsed.stores
                    telemetry = parsed

                if telemetry is None:
                    continue

                with feed_lock:
                    cur_mission = latest_mission
                    snapshot = latest_snapshot

                if (
                    not telemetry.occupied
                    or telemetry.aircraft != "F-16C_50"
                    or not telemetry.controllable
                ):
                    continue
                if telemetry.stores is None and latest_stores is not None:
                    telemetry = replace(telemetry, stores=latest_stores)

                if prev_model_time is None or telemetry.model_time <= prev_model_time:
                    prev_model_time = telemetry.model_time
                    continue
                dt = min(0.25, max(0.01, telemetry.model_time - prev_model_time))
                prev_model_time = telemetry.model_time

                # Abort only if a DCS bridge fault occurs on THIS active session
                # (ignore stale faults from prior runs).
                if (
                    args.arm
                    and telemetry.control_ack is not None
                    and telemetry.control_ack.fault
                    and telemetry.control_ack.session == session_id
                ):
                    print(
                        f"WARNING: DCS bridge fault={telemetry.control_ack.fault!r} "
                        f"at t={telemetry.model_time:.1f}s; disarming and pausing."
                    )
                    send_packet(AxisCommand(), telemetry.model_time, armed=False)
                    if args.resume_before:
                        with contextlib.suppress(PracticeError):
                            PracticeClient(timeout_s=3.0).request("pause")
                    return 3

                if director is None:
                    nearby = cur_mission.nearby_runways() if cur_mission is not None else ()
                    directory_rows = mission_log.directory.entries
                    catalog = merged_catalog(nearby, directory_rows)
                    surface = (
                        latest_airfield_surface(mission_log.path) if mission_log.path else None
                    )
                    director = IqtDirector(
                        spec,
                        runway_catalog=catalog,
                        surface_map=surface,
                        sortie_mode=args.sortie,
                        start_phase=args.start_phase,
                    )

                if director.needs_reslot:
                    if args.arm:
                        send_packet(
                            AxisCommand(wheel_brake=True, gear_down=True),
                            telemetry.model_time,
                            armed=False,
                        )
                    if snapshot is not None and snapshot.ownship_unit == "IQT-2":
                        print("Detected IQT-2 cockpit; starting Sortie 2!")
                        director.notify_reslot_complete(telemetry)
                        # Disarming during reslot retires the prior Export.lua session;
                        # mint a fresh session ID so Sortie 2 re-arms immediately.
                        session_id = secrets.token_hex(8)
                        sequence = 0
                        reslot_requested = False
                        continue
                    if args.auto_reslot and not reslot_requested:
                        reslot_requested = True
                        try:
                            switch_iqt_slot(spec.iqt2_unit_id, timeout_s=20.0)
                            print(
                                f"Requested offline slot switch to IQT-2 "
                                f"(unit {spec.iqt2_unit_id}); resuming..."
                            )
                            time.sleep(1.5)
                            PracticeClient(timeout_s=5.0).request("resume", timeout_s=15.0)
                            latest_stores = None
                        except PracticeError as exc:
                            print(f"Auto-reslot failed ({exc}); please manually reslot to IQT-2.")
                    continue

                cmd = director.update(
                    telemetry,
                    avionics=latest_avionics,
                    snapshot=snapshot,
                    mission_state=cur_mission,
                    dt=dt,
                )

                if args.arm:
                    send_packet(cmd, telemetry.model_time, armed=True)

                now_wall = time.monotonic()
                if now_wall - last_print_at >= 1.0 and director.last_status is not None:
                    last_print_at = now_wall
                    st = director.last_status
                    ack = telemetry.control_ack
                    ack_str = (
                        f"ACK={'ON' if ack.active else 'OFF'}"
                        + (f"({ack.fault})" if ack.fault else "")
                        if ack
                        else "ACK=NONE"
                    )
                    print(
                        f"[{mode_label}] t={telemetry.model_time:6.1f}s S{st.sortie} "
                        f"{st.phase}/{st.substage} | {ack_str} | {st.scoreboard_summary()} | "
                        f"hdg={telemetry.heading_deg or 0:05.1f} "
                        f"alt={telemetry.altitude_ft or 0:6.0f}ft "
                        f"ias={telemetry.ias_kts or 0:5.1f}kt "
                        f"gs={telemetry.ground_speed_kts or 0:5.1f}kt | {st.reason}",
                        flush=True,
                    )
                    av_log = None
                    if latest_avionics is not None and not st.phase.endswith("_TAXI"):
                        av_log = {
                            "stpt": latest_avionics.active_steerpoint,
                            "master_arm": latest_avionics.master_arm,
                            "ag": latest_avionics.is_ag_mode,
                            "hud": latest_avionics.hud_raw[:240],
                            "lmfd": latest_avionics.lmfd_raw[:1500],
                            "rmfd": latest_avionics.rmfd_raw[:1500],
                            "ded": latest_avionics.ded_raw[:240],
                            "rwr": latest_avionics.rwr_raw[:240],
                        }
                    stores_log: dict[str, float] | None = None
                    if telemetry.stores:
                        stores_log = {}
                        for s in telemetry.stores:
                            if s.count > 0:
                                stores_log[s.name] = stores_log.get(s.name, 0.0) + s.count
                    trace_file.write(
                        json.dumps(
                            {
                                "t": round(telemetry.model_time, 3),
                                "status": st.as_dict(),
                                "hdg": round(telemetry.heading_deg or 0.0, 1),
                                "alt_ft": round(telemetry.altitude_ft or 0.0, 1),
                                "ias_kts": round(telemetry.ias_kts or 0.0, 1),
                                "gear_down": telemetry.gear_down,
                                "pos": (
                                    [
                                        round(telemetry.position_m.x, 1),
                                        round(telemetry.position_m.y, 1),
                                        round(telemetry.position_m.z, 1),
                                    ]
                                    if telemetry.position_m is not None
                                    else None
                                ),
                                "stores": stores_log,
                                "avionics": av_log,
                            }
                        )
                        + "\n"
                    )
                    trace_file.flush()

                if director.complete:
                    if args.arm:
                        send_packet(
                            AxisCommand(wheel_brake=True, gear_down=True),
                            telemetry.model_time,
                            armed=False,
                        )
                    print("\n=== 93rd IQT CHECKRIDE COMPLETE ===")
                    if snapshot is not None:
                        for fid, label in IQT_FLAG_LABELS.items():
                            state = "Passed" if snapshot.flag_passed(fid) else "Not Passed"
                            print(f"  Flag {fid:2d} ({label:16s}): {state}")
                    return 0
            print("Run duration limit reached; disarming.")
            if args.arm and prev_model_time is not None:
                send_packet(AxisCommand(), prev_model_time, armed=False)
            return 0
        except KeyboardInterrupt:
            print("\nCtrl+C received; disarming and safing Master Arm / Laser Arm...")
            if args.arm and prev_model_time is not None:
                send_packet(AxisCommand(), prev_model_time, armed=False)
            if args.resume_before:
                with contextlib.suppress(PracticeError):
                    PracticeClient(timeout_s=3.0).request("pause")
            return 130
        finally:
            stop_poller.set()
            if args.resume_before:
                with contextlib.suppress(PracticeError):
                    PracticeClient(timeout_s=3.0).request("pause")


if __name__ == "__main__":
    raise SystemExit(main())
