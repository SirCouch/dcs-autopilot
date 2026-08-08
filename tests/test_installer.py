from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from dcs_ai_pilot.installer import (
    BEGIN_MARKER,
    EXPORTER_SOURCE,
    install_variant,
    uninstall_variant,
)


class InstallerTests(unittest.TestCase):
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

            install_variant(variant, exporter_source=EXPORTER_SOURCE)
            second = export_lua.read_bytes()
            self.assertEqual(first, second)
            self.assertEqual(second.count(BEGIN_MARKER), 1)

            uninstall_variant(variant)
            self.assertIn(b"-- existing callback", export_lua.read_bytes())
            self.assertNotIn(BEGIN_MARKER, export_lua.read_bytes())
            self.assertFalse((scripts / "DCSAIPilot" / "DCSAIPilotExport.lua").exists())
            self.assertFalse((scripts / "Hooks" / "DCSAIPilotMissionHook.lua").exists())

    def test_dry_run_does_not_create_files(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            variant = Path(temporary) / "DCS"
            variant.mkdir()
            install_variant(variant, exporter_source=EXPORTER_SOURCE, dry_run=True)
            self.assertFalse((variant / "Scripts").exists())


if __name__ == "__main__":
    unittest.main()
