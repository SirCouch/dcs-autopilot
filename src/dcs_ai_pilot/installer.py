"""Conservative installer for the Saved Games/DCS/Scripts Export.lua hook."""

from __future__ import annotations

import argparse
import re
import shutil
import tempfile
from contextlib import suppress
from datetime import datetime
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXPORTER_SOURCE = PROJECT_ROOT / "dcs" / "DCSAIPilotExport.lua"
MISSION_HOOK_SOURCE = PROJECT_ROOT / "dcs" / "DCSAIPilotMissionHook.lua"
PRACTICE_HOOK_SOURCE = PROJECT_ROOT / "dcs" / "DCSAIPilotPracticeHook.lua"
PRACTICE_HOOK_MARKER = b"DCSAIPilotPracticeHook v4"
EXPORTER_MARKER = b"DCSAIPilotExport v5"
MISSION_HOOK_MARKER = b"DCSAIPilotMissionHook v9"
# Earlier managed exporters remain recognised for upgrade and removal.
EXPORTER_MARKERS = (
    b"DCSAIPilotExport v2",
    b"DCSAIPilotExport v3",
    b"DCSAIPilotExport v4",
    EXPORTER_MARKER,
)
PRACTICE_HOOK_MARKERS = (
    b"DCSAIPilotPracticeHook v1",
    b"DCSAIPilotPracticeHook v2",
    b"DCSAIPilotPracticeHook v3",
    PRACTICE_HOOK_MARKER,
)
MISSION_HOOK_MARKERS = (
    b"DCSAIPilotMissionHook v1",
    b"DCSAIPilotMissionHook v2",
    b"DCSAIPilotMissionHook v3",
    b"DCSAIPilotMissionHook v4",
    b"DCSAIPilotMissionHook v5",
    b"DCSAIPilotMissionHook v6",
    b"DCSAIPilotMissionHook v7",
    b"DCSAIPilotMissionHook v8",
    MISSION_HOOK_MARKER,
)
BEGIN_MARKER = b"-- DCS AI Pilot BEGIN (managed by install_export.py)"
END_MARKER = b"-- DCS AI Pilot END"
MANAGED_PATTERN = re.compile(
    rb"(?m)^" + re.escape(BEGIN_MARKER) + rb"\r?\n.*?^" + re.escape(END_MARKER) + rb"(?:\r?\n)?",
    re.DOTALL,
)


def loader_block(newline: bytes) -> bytes:
    return newline.join(
        (
            BEGIN_MARKER,
            b"pcall(function()",
            b'    local lfs = require("lfs")',
            b"    dofile(lfs.writedir() .. [[Scripts\\DCSAIPilot\\DCSAIPilotExport.lua]])",
            b"end)",
            END_MARKER,
            b"",
        )
    )


def remove_managed_block(original: bytes) -> bytes:
    return MANAGED_PATTERN.sub(b"", original)


def install_export_bytes(original: bytes) -> bytes:
    newline = b"\r\n" if b"\r\n" in original else b"\n"
    unmanaged = remove_managed_block(original).rstrip(b"\r\n")
    prefix = unmanaged + newline * 2 if unmanaged else b""
    return prefix + loader_block(newline)


def uninstall_export_bytes(original: bytes) -> bytes:
    updated = remove_managed_block(original)
    if updated == original:
        return original
    newline = b"\r\n" if b"\r\n" in original else b"\n"
    return updated.rstrip(b"\r\n") + newline if updated.strip() else b""


def detected_variants(saved_games_root: Path) -> list[Path]:
    if not saved_games_root.is_dir():
        return []
    return sorted(
        (
            child
            for child in saved_games_root.iterdir()
            if child.is_dir()
            and child.name.lower().startswith("dcs")
            and ((child / "Config").exists() or (child / "Scripts").exists())
        ),
        key=lambda item: item.name.lower(),
    )


def resolve_variants(saved_games_root: Path, requested: list[str]) -> list[Path]:
    variants = (
        [saved_games_root / name for name in requested]
        if requested
        else detected_variants(saved_games_root)
    )
    missing = [path for path in variants if not path.is_dir()]
    if missing:
        raise FileNotFoundError(f"DCS Saved Games profile not found: {missing[0]}")
    if not variants:
        raise FileNotFoundError(f"no DCS Saved Games profiles found below {saved_games_root}")
    return variants


def _backup(path: Path) -> Path:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    candidate = path.with_name(f"{path.name}.dcs-ai-pilot-{stamp}.bak")
    suffix = 1
    while candidate.exists():
        candidate = path.with_name(f"{path.name}.dcs-ai-pilot-{stamp}-{suffix}.bak")
        suffix += 1
    shutil.copy2(path, candidate)
    return candidate


def _atomic_write(path: Path, content: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{path.name}.", suffix=".tmp", dir=path.parent
    )
    temporary = Path(temporary_name)
    try:
        with open(descriptor, "wb", closefd=True) as stream:
            stream.write(content)
            stream.flush()
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()


def install_practice_hook(variant: Path, *, dry_run: bool = False) -> list[str]:
    source = PRACTICE_HOOK_SOURCE.read_bytes()
    if PRACTICE_HOOK_MARKER not in source:
        raise RuntimeError(f"unrecognized practice hook source: {PRACTICE_HOOK_SOURCE}")
    destination = variant / "Scripts" / "Hooks" / "DCSAIPilotPracticeHook.lua"
    current = destination.read_bytes() if destination.exists() else None
    if current == source:
        return [f"practice hook already current at {destination}"]
    if dry_run:
        return [f"would copy practice hook to {destination}"]
    messages = []
    if destination.exists():
        messages.append(f"backed up practice hook to {_backup(destination).name}")
    _atomic_write(destination, source)
    return [*messages, f"copied practice hook to {destination}"]


def install_variant(
    variant: Path,
    *,
    exporter_source: Path = EXPORTER_SOURCE,
    mission_hook_source: Path = MISSION_HOOK_SOURCE,
    dry_run: bool = False,
) -> list[str]:
    source = exporter_source.read_bytes()
    hook_source = mission_hook_source.read_bytes()
    if EXPORTER_MARKER not in source:
        raise RuntimeError(f"unrecognized exporter source: {exporter_source}")
    if MISSION_HOOK_MARKER not in hook_source:
        raise RuntimeError(f"unrecognized mission hook source: {mission_hook_source}")
    scripts = variant / "Scripts"
    export_lua = scripts / "Export.lua"
    destination = scripts / "DCSAIPilot" / "DCSAIPilotExport.lua"
    hook_destination = scripts / "Hooks" / "DCSAIPilotMissionHook.lua"
    original = export_lua.read_bytes() if export_lua.exists() else b""
    updated = install_export_bytes(original)
    messages: list[str] = []
    if updated != original:
        if dry_run:
            messages.append(f"would update {export_lua}")
        else:
            if export_lua.exists():
                messages.append(f"backed up Export.lua to {_backup(export_lua).name}")
            _atomic_write(export_lua, updated)
            messages.append(f"updated {export_lua}")
    else:
        messages.append(f"loader already current in {export_lua}")

    current = destination.read_bytes() if destination.exists() else None
    if current != source:
        if dry_run:
            messages.append(f"would copy exporter to {destination}")
        else:
            if destination.exists():
                messages.append(f"backed up existing exporter to {_backup(destination).name}")
            _atomic_write(destination, source)
            messages.append(f"copied exporter to {destination}")
    else:
        messages.append(f"exporter already current at {destination}")

    current_hook = hook_destination.read_bytes() if hook_destination.exists() else None
    if current_hook != hook_source:
        if dry_run:
            messages.append(f"would copy mission hook to {hook_destination}")
        else:
            if hook_destination.exists():
                messages.append(
                    f"backed up existing mission hook to {_backup(hook_destination).name}"
                )
            _atomic_write(hook_destination, hook_source)
            messages.append(f"copied mission hook to {hook_destination}")
    else:
        messages.append(f"mission hook already current at {hook_destination}")
    messages.extend(install_practice_hook(variant, dry_run=dry_run))
    return messages


def uninstall_variant(variant: Path, *, dry_run: bool = False) -> list[str]:
    scripts = variant / "Scripts"
    export_lua = scripts / "Export.lua"
    destination = scripts / "DCSAIPilot" / "DCSAIPilotExport.lua"
    hook_destination = scripts / "Hooks" / "DCSAIPilotMissionHook.lua"
    messages: list[str] = []
    if export_lua.exists():
        original = export_lua.read_bytes()
        updated = uninstall_export_bytes(original)
        if updated != original:
            if dry_run:
                messages.append(f"would remove loader from {export_lua}")
            else:
                backup = _backup(export_lua)
                _atomic_write(export_lua, updated)
                messages.append(f"removed loader (backup {backup.name})")
        else:
            messages.append(f"no managed loader in {export_lua}")
    if destination.exists():
        content = destination.read_bytes()
        if not any(marker in content for marker in EXPORTER_MARKERS):
            messages.append(f"left unrecognized exporter untouched: {destination}")
        elif dry_run:
            messages.append(f"would remove {destination}")
        else:
            destination.unlink()
            messages.append(f"removed {destination}")
            with suppress(OSError):
                destination.parent.rmdir()
    if hook_destination.exists():
        content = hook_destination.read_bytes()
        if not any(marker in content for marker in MISSION_HOOK_MARKERS):
            messages.append(f"left unrecognized mission hook untouched: {hook_destination}")
        elif dry_run:
            messages.append(f"would remove {hook_destination}")
        else:
            hook_destination.unlink()
            messages.append(f"removed {hook_destination}")
    practice_destination = scripts / "Hooks" / "DCSAIPilotPracticeHook.lua"
    if practice_destination.exists():
        if not any(marker in practice_destination.read_bytes() for marker in PRACTICE_HOOK_MARKERS):
            messages.append(f"left unrecognized practice hook untouched: {practice_destination}")
        elif dry_run:
            messages.append(f"would remove {practice_destination}")
        else:
            backup = _backup(practice_destination)
            practice_destination.unlink()
            messages.append(f"removed {practice_destination} (backup {backup.name})")
    return messages


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Install the guarded DCS AI Pilot Export.lua bridge."
    )
    parser.add_argument("--saved-games-root", type=Path, default=Path.home() / "Saved Games")
    parser.add_argument("--variant", action="append", default=[], metavar="NAME")
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--uninstall", action="store_true")
    parser.add_argument(
        "--practice-only", action="store_true",
        help="install only the practice reset hook, preserving the current flight bridge",
    )
    args = parser.parse_args(argv)
    if args.practice_only and args.uninstall:
        parser.error("--practice-only cannot be combined with --uninstall")
    try:
        variants = resolve_variants(args.saved_games_root.resolve(), args.variant)
        operation = uninstall_variant if args.uninstall else install_variant
        if args.practice_only:
            operation = install_practice_hook
        for variant in variants:
            print(f"{'Uninstalling from' if args.uninstall else 'Installing into'} {variant.name}")
            for message in operation(variant, dry_run=args.dry_run):
                print(f"  {message}")
    except (FileNotFoundError, OSError, RuntimeError) as exc:
        print(f"ERROR: {exc}")
        return 1
    if args.dry_run:
        print("Dry run only; no files changed.")
    else:
        print("Done. Restart DCS if it is running.")
    return 0
