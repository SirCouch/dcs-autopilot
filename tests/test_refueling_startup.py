"""Exercise the startup wait with mocked Windows process and practice reads."""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

POWERSHELL = shutil.which("powershell") or shutil.which("pwsh")
ROOT = Path(__file__).resolve().parents[1]


def quoted(path: Path) -> str:
    return "'"+str(path).replace("'", "''")+"'"


@unittest.skipUnless(POWERSHELL, "PowerShell is required for startup wait tests")
class RefuelingStartupTests(unittest.TestCase):
    def run_case(self, case: str):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            mission, evidence = directory/"practice.miz", directory/"evidence"
            mission.write_bytes(b"verified fixture")
            digest = hashlib.sha256(mission.read_bytes()).hexdigest()
            mission.with_suffix(".json").write_text(json.dumps({"output_sha256": digest}))
            script = directory/"exercise.ps1"
            script.write_text(
                f"""param([string]$CaseName)
$ErrorActionPreference = 'Stop'
. {quoted(ROOT/'scripts/wait_refueling_startup.ps1')}
$fixture = {quoted(mission)}
$executable = {quoted(directory/'DCS.exe')}
$evidence = {quoted(evidence)}
$created = [DateTime]'2026-10-03T12:00:00Z'
$script:statusCalls = 0
function Start-Process {{ throw 'The startup waiter must not launch DCS.' }}
function Stop-Process {{ throw 'The startup waiter must not stop DCS.' }}
function Get-Process {{
    param($Id, $ErrorAction)
    if ($Id -ne 123) {{ throw 'Wrong process queried.' }}
    if ($CaseName -eq 'dead') {{ throw 'Spawned process is gone.' }}
    $start = $created
    if ($CaseName -eq 'reused' -or ($CaseName -eq 'changed_after_read' -and $script:statusCalls)) {{
        $start = $created.AddSeconds(1)
    }}
    $path = $executable
    if ($CaseName -eq 'wrong_executable') {{ $path = $fixture }}
    [pscustomobject]@{{Id=123;HasExited=$false;StartTime=$start;Path=$path}}
}}
function Get-NetUDPEndpoint {{
    param($LocalPort, $ErrorAction)
    if ($LocalPort -ne 34393) {{ throw 'Only the read-only practice port may be inspected.' }}
    if ($CaseName -eq 'no_hook') {{ return }}
    $owner = 123
    if ($CaseName -eq 'wrong_owner' -or ($CaseName -eq 'owner_changed' -and $script:statusCalls)) {{
        $owner = 999
    }}
    $address = '127.0.0.1'
    if ($CaseName -eq 'wide_bind') {{ $address = '0.0.0.0' }}
    [pscustomobject]@{{OwningProcess=$owner;LocalAddress=$address}}
}}
$readStatus = {{
    $script:statusCalls += 1
    if ($CaseName -eq 'transient' -and $script:statusCalls -eq 1) {{
        throw 'Hook not responding yet.'
    }}
    if ($CaseName -eq 'slow_read') {{ Start-Sleep -Milliseconds 1100 }}
    $state = [ordered]@{{
        ok=$true;offline=$true;paused=$true;loading=$false;mission=$fixture;generation=1
        aircraft_present=$true;player_unit='1';reset_available=$true;reset_state='idle'
        ticket='must-not-be-persisted';error=''
    }}
    if ($CaseName -eq 'loading' -and $script:statusCalls -eq 1) {{
        $state.mission=''; $state.loading=$true; $state.aircraft_present=$false
    }}
    if ($CaseName -eq 'wrong_mission') {{ $state.mission=$executable }}
    if ($CaseName -eq 'online') {{ $state.offline=$false }}
    if ($CaseName -eq 'running') {{ $state.paused=$false }}
    if ($CaseName -eq 'no_reset') {{ $state.reset_available=$false }}
    if ($CaseName -eq 'failed_reset') {{ $state.reset_state='failed' }}
    if ($CaseName -eq 'missing_loading') {{ $state.Remove('loading') }}
    if ($CaseName -eq 'missing_ok') {{ $state.Remove('ok') }}
    if ($CaseName -eq 'string_bool') {{ $state.paused='True' }}
    if ($CaseName -eq 'false_ok') {{ $state.ok=$false }}
    if ($CaseName -eq 'fixture_changed') {{ [IO.File]::WriteAllText($fixture, 'changed') }}
    if ($CaseName -eq 'sidecar_changed') {{
        $sidecar = [IO.Path]::ChangeExtension($fixture, '.json')
        [IO.File]::WriteAllText($sidecar, '{{"output_sha256":"changed"}}')
    }}
    [pscustomobject]$state
}}
$seconds = 3
if ($CaseName -in @('no_hook','running','no_reset','slow_read','missing_loading')) {{ $seconds=1 }}
$arguments = @{{
    ExpectedProcessId=123; ExpectedStartTicks=$created.ToUniversalTime().Ticks
    ExecutablePath=$executable; Mission=$fixture; ExpectedHash='{digest}'
    WaitSeconds=$seconds; EvidencePath=$evidence; ReadStatus=$readStatus
}}
$result = Wait-RefuelingStartup @arguments
$result | Add-Member -NotePropertyName status_calls -NotePropertyValue $script:statusCalls
$result | ConvertTo-Json -Depth 8
""", encoding="utf-8")
            result = subprocess.run(
                [POWERSHELL, "-NoProfile", "-NonInteractive", "-File", str(script), case],
                capture_output=True, text=True, timeout=12, check=False)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            report = json.loads(result.stdout)
            saved = json.loads((evidence/"report.json").read_text(encoding="utf-8-sig"))
            observations = (evidence/"observations.ndjson").read_text(encoding="utf-8-sig")
            self.assertEqual(saved["status"], report["status"])
            self.assertFalse(report["authority"])
            self.assertNotIn("must-not-be-persisted", observations)
            return report, [json.loads(line) for line in observations.splitlines()]

    def test_ready_fixture_and_slow_loading_or_transient_status_succeed(self):
        for case in ("ready", "loading", "transient"):
            with self.subTest(case=case):
                report, observations = self.run_case(case)
                self.assertEqual(report["status"], "ready", report)
                self.assertEqual(observations[-1]["status"], "ready")
                if case != "ready":
                    self.assertGreater(report["status_calls"], 1)

    def test_process_identity_and_port_ownership_fail_closed(self):
        for case in ("dead", "reused", "wrong_executable", "wrong_owner", "wide_bind",
                     "changed_after_read", "owner_changed"):
            with self.subTest(case=case):
                report, _ = self.run_case(case)
                self.assertEqual(report["status"], "failed", report)
                self.assertTrue(report["reason"])

    def test_wrong_mission_mode_fixture_or_lifecycle_fails(self):
        for case in ("wrong_mission", "online", "fixture_changed", "sidecar_changed",
                     "failed_reset", "missing_loading", "missing_ok", "string_bool", "false_ok"):
            with self.subTest(case=case):
                report, _ = self.run_case(case)
                self.assertEqual(report["status"], "failed", report)

    def test_timeout_never_promotes_an_unready_or_late_status(self):
        for case in ("no_hook", "running", "no_reset", "slow_read"):
            with self.subTest(case=case):
                report, _ = self.run_case(case)
                self.assertEqual(report["status"], "timeout", report)
                self.assertLess(report["elapsed_s"], 2.5)
                if case == "no_hook":
                    self.assertEqual(report["status_calls"], 0)
