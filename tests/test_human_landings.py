from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

from dcs_ai_pilot.human_landings import (
    DEFAULT_HUMAN_LANDING_REFERENCE,
    analyze_pass_archive,
    audit_tacview_archive,
    parse_pass_report,
)


def report(identity: str, score: float, spacing: float) -> str:
    return f"""=== F-16 LANDING TRAINER v0.3.0 ===
{identity} | Test AFB RWY 01 | profile OVERHEAD
pass 1 this circuit | entry INITIAL | full stop

DOWNWIND
  ++ Lateral spacing        {spacing:.2f} nm                  100 / 100 pts

FINAL SCORE  {score:.1f} / 100
"""


class HumanLandingTests(unittest.TestCase):
    def test_parse_report_with_and_without_aircraft_identity(self) -> None:
        identified = parse_pass_report("pilot.txt", report("Pilot | Jet", 90.0, 1.2))
        anonymous = parse_pass_report("pilot2.txt", report("Pilot", 90.0, 1.1))
        self.assertEqual(identified.aircraft_identity, "Jet")
        self.assertEqual(anonymous.aircraft_identity, "")
        self.assertEqual(identified.metrics["downwind_spacing_nm"], 1.2)

    def test_waze_is_excluded_before_qualification_and_statistics(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            archive_path = Path(directory) / "passes.zip"
            with ZipFile(archive_path, "w") as archive:
                archive.writestr("good.txt", report("Good Pilot", 90.0, 1.2))
                archive.writestr("low.txt", report("Learning Pilot", 70.0, 1.8))
                archive.writestr("DISCO-WAZE.txt", report("DISCO | WAZE", 99.0, 9.9))
            analysis = analyze_pass_archive(archive_path)
        self.assertEqual(analysis["counts"]["total"], 3)
        self.assertEqual(analysis["counts"]["excluded_by_identity"], 1)
        self.assertEqual(analysis["counts"]["qualified_for_reference"], 1)
        self.assertEqual(analysis["metrics"]["downwind_spacing_nm"]["median"], 1.2)

    def test_tacview_identity_audit_excludes_waze_samples(self) -> None:
        acmi = """FileType=text/acmi/tacview
FileVersion=2.2
#1
101,T=1|2|3,Type=Air+FixedWing,Name=F-16C_50,Pilot=Good Pilot
102,T=1|2|3,Type=Air+FixedWing,Name=F-16C_50,Pilot=DISCO | WAZE
#2
101,T=1.1|2.1|3
102,T=1.1|2.1|3
"""
        with tempfile.TemporaryDirectory() as directory:
            archive_path = Path(directory) / "track.zip.acmi"
            with ZipFile(archive_path, "w") as archive:
                archive.writestr("track.txt.acmi", acmi)
            audit = audit_tacview_archive(archive_path)
        self.assertEqual(audit["included_trajectory_objects"], 1)
        self.assertEqual(audit["excluded_trajectory_objects"], 1)
        self.assertEqual(audit["included_transform_samples"], 2)
        self.assertEqual(audit["excluded_transform_samples"], 2)

    def test_bundled_reference_records_provenance_and_exclusion(self) -> None:
        reference = DEFAULT_HUMAN_LANDING_REFERENCE
        self.assertEqual(reference.excluded_markers, ("WAZE",))
        self.assertEqual(reference.total_reports, 42)
        self.assertEqual(reference.excluded_reports, 4)
        self.assertEqual(reference.qualified_reports, 13)
        self.assertEqual(reference.metric("final_rollout_reference_kcas").median, 190)


if __name__ == "__main__":
    unittest.main()
