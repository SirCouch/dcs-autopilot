from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from dcs_ai_pilot.installer import (
    BEGIN_MARKER,
    EXPORTER_SOURCE,
    install_practice_hook,
    install_variant,
    uninstall_variant,
)


class InstallerTests(unittest.TestCase):
    def test_updating_a_managed_exporter_also_creates_a_backup(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            destination = variant / "Scripts/DCSAIPilot/DCSAIPilotExport.lua"
            destination.parent.mkdir(parents=True)
            previous = b"-- DCSAIPilotExport v2\n-- earlier managed version\n"
            destination.write_bytes(previous)
            install_variant(variant, exporter_source=EXPORTER_SOURCE)
            self.assertEqual(next(destination.parent.glob("*.bak")).read_bytes(), previous)
            self.assertEqual(destination.read_bytes(), EXPORTER_SOURCE.read_bytes())
            install_variant(variant, exporter_source=EXPORTER_SOURCE)
            self.assertEqual(len(list(destination.parent.glob("*.bak"))), 1)

    def test_install_is_idempotent_and_preserves_existing_hook(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            scripts = variant / "Scripts"
            scripts.mkdir(parents=True)
            export_lua = scripts / "Export.lua"
            existing = b"-- existing callback\r\nLuaExportStart = oldStart\r\n"
            export_lua.write_bytes(existing)

            install_variant(variant, exporter_source=EXPORTER_SOURCE)
            first = export_lua.read_bytes()
            self.assertIn(existing.rstrip(), first)
            self.assertEqual(first.count(BEGIN_MARKER), 1)
            self.assertTrue((scripts / "DCSAIPilot" / "DCSAIPilotExport.lua").is_file())
            self.assertTrue((scripts / "Hooks" / "DCSAIPilotMissionHook.lua").is_file())
            self.assertTrue((scripts / "Hooks" / "DCSAIPilotPracticeHook.lua").is_file())

            install_variant(variant, exporter_source=EXPORTER_SOURCE)
            second = export_lua.read_bytes()
            self.assertEqual(first, second)
            self.assertEqual(second.count(BEGIN_MARKER), 1)

            uninstall_variant(variant)
            self.assertIn(b"-- existing callback", export_lua.read_bytes())
            self.assertNotIn(BEGIN_MARKER, export_lua.read_bytes())
            self.assertFalse((scripts / "DCSAIPilot" / "DCSAIPilotExport.lua").exists())
            self.assertFalse((scripts / "Hooks" / "DCSAIPilotMissionHook.lua").exists())
            self.assertFalse((scripts / "Hooks" / "DCSAIPilotPracticeHook.lua").exists())

    def test_dry_run_does_not_create_files(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            variant.mkdir()
            install_variant(variant, exporter_source=EXPORTER_SOURCE, dry_run=True)
            self.assertFalse((variant / "Scripts").exists())

    def test_practice_only_install_preserves_bridge_and_backs_up_updates(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            hooks = variant / "Scripts" / "Hooks"
            hooks.mkdir(parents=True)
            bridge = variant / "Scripts" / "Export.lua"
            bridge.write_bytes(b"-- user callback\n")
            destination = hooks / "DCSAIPilotPracticeHook.lua"
            original = b"-- earlier local hook\n"
            destination.write_bytes(original)
            install_practice_hook(variant, dry_run=True)
            self.assertEqual(destination.read_bytes(), original)
            install_practice_hook(variant)
            self.assertEqual(bridge.read_bytes(), b"-- user callback\n")
            backups = list(hooks.glob("*.bak"))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_bytes(), original)
            first = destination.read_bytes()
            install_practice_hook(variant)
            self.assertEqual(destination.read_bytes(), first)
            self.assertEqual(len(list(hooks.glob("*.bak"))), 1)

    def test_uninstall_preserves_unknown_practice_hook(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            destination = variant / "Scripts" / "Hooks" / "DCSAIPilotPracticeHook.lua"
            destination.parent.mkdir(parents=True)
            destination.write_bytes(b"-- owned by another project\n")
            uninstall_variant(variant)
            self.assertTrue(destination.exists())

    def test_uninstall_recognizes_previous_practice_hook_version(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            destination = variant / "Scripts" / "Hooks" / "DCSAIPilotPracticeHook.lua"
            destination.parent.mkdir(parents=True)
            original = b"-- DCSAIPilotPracticeHook v1\n"
            destination.write_bytes(original)
            uninstall_variant(variant)
            self.assertFalse(destination.exists())
            self.assertEqual(next(destination.parent.glob("*.bak")).read_bytes(), original)


if __name__ == "__main__":
    unittest.main()
