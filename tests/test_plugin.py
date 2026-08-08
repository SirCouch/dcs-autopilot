from __future__ import annotations

import json
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class PluginContractTests(unittest.TestCase):
    def test_manifest_and_mcp_launcher_are_consistent(self) -> None:
        manifest = json.loads((ROOT / ".codex-plugin" / "plugin.json").read_text())
        mcp = json.loads((ROOT / ".mcp.json").read_text())
        self.assertEqual(manifest["name"], "dcs-ai-pilot")
        self.assertEqual(manifest["mcpServers"], "./.mcp.json")
        self.assertEqual(manifest["version"], "0.3.0")
        flight = mcp["mcpServers"]["flight"]
        self.assertEqual(flight["command"], "uv")
        self.assertIn("dcs-ai-pilot-mcp", flight["args"])


if __name__ == "__main__":
    unittest.main()
