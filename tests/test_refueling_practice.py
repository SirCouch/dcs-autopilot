from __future__ import annotations

import copy
import hashlib
import json
import math
import re
import shutil
import subprocess
import tempfile
import unittest
import zipfile
from pathlib import Path

from scripts.prepare_refueling_practice import LUA, prepare

BACKGROUND_MISSION = b'''mission = {
    theatre="Test", weather={wind={atGround={speed=2,dir=100}}},start_time=60000,
    trig={},trigrules={},triggers={zones={{name="Preserved",zoneId=1,radius=1000}}},
    coalition={blue={country={{plane={group={
      {name="Player",groupId=1,start_time=0,frequency=305,modulation=0,
       units={{name="Player unit",unitId=1,type="F-16C_50",skill="Player",
               payload={fuel=1949},Radio={[1]={channels={[1]=305}}}}},
       route={points={{},{x=0,y=0}}}},
      {name="Tanker",groupId=2,start_time=0,
       units={{name="Tanker unit",unitId=2,type="KC-135",skill="High",
               x=100,y=200,alt=8000,heading=.7,speed=211}},
       route={points={{x=100,y=200,alt=8000,speed=211,
          task={id="ComboTask",params={tasks={{id="Tanker",params={}},
               {id="Orbit",params={pattern="Race-Track",altitude=8000,speed=211}}}}}},
          {x=30000,y=90000,alt=8000,speed=211}}}},
      {name="Active airliner",groupId=3,start_time=0,lateActivation=false,
       units={{name="Airliner unit",unitId=3,type="IL-76MD",skill="High"}},
       route={points={{x=123,y=456,task={id="Orbit",params={}}}}}},
      {name="Late flight",groupId=4,start_time=0,lateActivation=true,
       units={{name="Late unit",unitId=4,type="C-130",skill="High"}},route={points={}}},
      {name="Delayed flight",groupId=5,start_time=30,
       units={{name="Delayed unit",unitId=5,type="C-130",skill="High"}},route={points={}}},
      {name="Uncontrolled flight",groupId=6,start_time=0,uncontrolled=true,
       units={{name="Uncontrolled unit",unitId=6,type="C-130",skill="High"}},route={points={}}}
    }},helicopter={group={
      {name="Active helicopter",groupId=7,start_time=0,
       units={{name="Helicopter unit",unitId=7,type="UH-1H",skill="High"}},route={points={}}}
    }},vehicle={group={{name="Ground",groupId=8,units={{name="Ground unit",unitId=8}}}}},
    static={group={{name="Static",groupId=9,units={{name="Static unit",unitId=9}}}}}
    }}}}
}'''


def read_mission(path: Path) -> dict:
    """Load trusted test tables to compare all mission fields, not selected metadata."""
    encoder = LUA.split("local function encode", 1)[1].split("local output =", 1)[0]
    reader = ('local scope={}\nassert(loadfile(arg[1],"t",scope))()\nlocal function encode'
              + encoder + 'print(encode(scope.mission,true))\n')
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        script, mission = root / "read.lua", root / "mission.lua"
        script.write_text(reader, encoding="utf-8")
        with zipfile.ZipFile(path) as archive:
            mission.write_bytes(archive.read("mission"))
        result = subprocess.run([shutil.which("texlua"), str(script), str(mission)],
                                text=True, capture_output=True, check=True)
        return json.loads(result.stdout)


class RefuelingPracticeTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("texlua"), "texlua required for the trusted mission fixture")
    def test_background_comparison_is_opt_in_and_only_removes_active_unrelated_groups(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source.miz"
            with zipfile.ZipFile(source, "w") as archive:
                archive.writestr("mission", BACKGROUND_MISSION)
                archive.writestr("audio.ogg", b"unchanged audio asset")
            before = source.read_bytes()
            source_hash = hashlib.sha256(before).hexdigest()
            settings = {"aft_m": 65, "below_m": 18, "receiver_speed_delta_mps": -6}
            default = prepare(source, root / "default.miz", **settings)
            explicit = prepare(source, root / "false.miz", **settings,
                               remove_active_background_aircraft=False)
            self.assertEqual(default["output_sha256"], explicit["output_sha256"])
            self.assertNotIn("removed_active_background_aircraft", default)
            metadata = prepare(source, root / "diagnostic.miz", **settings,
                               remove_active_background_aircraft=True,
                               expected_source_sha256=source_hash)
            removed = list(metadata["removed_active_background_aircraft"].values())
            self.assertEqual({entry["group"]["groupId"] for entry in removed}, {3, 7})
            expected = read_mission(root / "default.miz")
            expected_removed = {}
            for side in expected["coalition"].values():
                for country in side.get("country", {}).values():
                    for category in ("plane", "helicopter"):
                        if category not in country:
                            continue
                        groups = country[category]["group"]
                        keep = []
                        for index in sorted(groups, key=int):
                            group = groups[index]
                            if group["groupId"] in (3, 7):
                                expected_removed[group["groupId"]] = group
                            else:
                                keep.append(group)
                        country[category]["group"] = {str(i): g for i, g in enumerate(keep, 1)}
            self.assertEqual(read_mission(root / "diagnostic.miz"), expected)
            self.assertEqual({entry["group"]["groupId"]: entry["group"] for entry in removed},
                             expected_removed)
            for key in ("receiver", "receiver_route", "tanker", "tanker_route", "weather"):
                self.assertEqual(metadata[key], default[key])
            with zipfile.ZipFile(root / "diagnostic.miz") as archive:
                self.assertEqual(archive.read("audio.ogg"), b"unchanged audio asset")
            self.assertEqual(metadata["source_sha256"], source_hash)
            self.assertEqual(source.read_bytes(), before)

    @unittest.skipUnless(shutil.which("texlua"), "texlua required for the trusted mission fixture")
    def test_background_comparison_rejects_ambiguous_identity_and_external_references(self):
        mutations = (
            (b"groupId=3", b"groupId=2"),
            (b"groupId=3", b"groupId=true"),
            (b"unitId=3", b"unitId=2"),
            (b'name="Active airliner"', b'name="Tanker"'),
            (b"lateActivation=false", b'lateActivation="false"'),
            (b"groupId=3,start_time=0", b"groupId=3,start_time=-1"),
            (b"trigrules={}", b"trigrules={{actions={{predicate='a_activate_group',group=3}}}}"),
            (b"trig={}", b"trig={actions={'a_activate_group(3);'}}"),
            (b"trig={}", b'''trig={actions={'Unit.getByName("Airliner unit");'}}'''),
        )
        missions = [BACKGROUND_MISSION.replace(old, new) for old, new in mutations]
        missions.append(BACKGROUND_MISSION.replace(b"unitId=3", b"unitId=30").replace(
            b"trig={}", b"trig={actions={'a_unit_argument(30, 0);'}}"))
        for index, mission in enumerate(missions):
            with self.subTest(mutation=index), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                source, output = root / "source.miz", root / "rejected.miz"
                with zipfile.ZipFile(source, "w") as archive:
                    archive.writestr("mission", mission)
                before = source.read_bytes()
                with self.assertRaises(subprocess.CalledProcessError) as caught:
                    prepare(source, output, remove_active_background_aircraft=True)
                self.assertRegex(caught.exception.stdout + caught.exception.stderr,
                                 "background comparison requires|remaining mission")
                self.assertFalse(output.exists())
                self.assertEqual(source.read_bytes(), before)

    def test_source_hash_and_opt_in_type_guards_run_before_output(self):
        for value in (1, 0, None, "true", []):
            with self.subTest(flag=value), self.assertRaisesRegex(ValueError, "must be boolean"):
                prepare(Path("missing.miz"), Path("unused.miz"),
                        remove_active_background_aircraft=value)
        for value in (True, "", "x"*64, "A"*64, "0"*63):
            with self.subTest(hash=value), self.assertRaisesRegex(ValueError, "source hash"):
                prepare(Path("missing.miz"), Path("unused.miz"), expected_source_sha256=value)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source, output = root / "source.miz", root / "rejected.miz"
            source.write_bytes(b"need not be parsed if its identity differs")
            with self.assertRaisesRegex(ValueError, "hash differs"):
                prepare(source, output, expected_source_sha256="0"*64)
            self.assertFalse(output.exists())

    @unittest.skipUnless(shutil.which("texlua"), "texlua required for the trusted mission fixture")
    def test_background_script_guard_distinguishes_unit_and_group_id_namespaces(self):
        mission = BACKGROUND_MISSION.replace(b"unitId=3", b"unitId=92").replace(
            b"groupId=4", b"groupId=92")
        for call, allowed in (("a_activate_group(92);", True),
                              ("a_unit_argument(92, 0);", False),
                              ("unknown_action(92);", False)):
            with self.subTest(call=call), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                source, output = root / "source.miz", root / "diagnostic.miz"
                modified = mission.replace(b"trig={}", f"trig={{actions={{'{call}'}}}}".encode())
                with zipfile.ZipFile(source, "w") as archive:
                    archive.writestr("mission", modified)
                if allowed:
                    prepare(source, output, remove_active_background_aircraft=True)
                    actual = read_mission(output)
                    self.assertEqual(actual["trig"]["actions"]["1"], call)
                    groups = actual["coalition"]["blue"]["country"]["1"]["plane"]["group"]
                    self.assertIn(92, {group["groupId"] for group in groups.values()})
                else:
                    with self.assertRaises(subprocess.CalledProcessError) as caught:
                        prepare(source, output, remove_active_background_aircraft=True)
                    self.assertIn("remaining mission script", caught.exception.stdout)
                    self.assertFalse(output.exists())

    @unittest.skipUnless(shutil.which("texlua"), "texlua required for the trusted mission fixture")
    def test_optional_tanker_leg_changes_only_second_point_position(self):
        mission = b'''mission = {
          theatre="Test", weather={wind={atGround={speed=2,dir=100}}},
          start_time=60000,date={Year=2018,Month=11,Day=1},
          coalition={blue={country={{plane={group={
            {name="Player", units={{name="Player",unitId=1,type="F-16C_50",skill="Player",
                payload={fuel=1949,pylons={}},Radio={[1]={channels={[1]=305}}}}},
             route={points={{},{x=0,y=0}}}},
            {name="Tanker", frequency=305,modulation=0,
             units={{name="Tanker",unitId=3,type="KC-135",skill="High",
                      x=100,y=200,alt=8000,heading=.7,speed=211}},
             route={routeRelativeTOT=true,points={
                {x=100,y=200,alt=8000,speed=211,ETA=0,ETA_locked=true,
                 task={id="ComboTask",params={tasks={
                    {id="Tanker",params={}},
                    {id="Orbit",params={pattern="Race-Track",altitude=8000,speed=211}}
                 }}}},
                {x=100100,y=500200,alt=8000,speed=211,ETA=673,ETA_locked=false,
                 speed_locked=true,task={id="ComboTask",params={tasks={}}}},
                {x=100300,y=500400,alt=8100,speed=210,task={id="ComboTask",params={}}}
             }}}
          }}}}}}
        }'''
        original_route = {
            "routeRelativeTOT": True,
            "points": {
                "1": {"x": 100, "y": 200, "alt": 8000, "speed": 211, "ETA": 0,
                      "ETA_locked": True, "task": {"id": "ComboTask", "params": {
                          "tasks": {"1": {"id": "Tanker", "params": {}},
                                    "2": {"id": "Orbit", "params": {
                                        "pattern": "Race-Track", "altitude": 8000,
                                        "speed": 211}}}}}},
                "2": {"x": 100100, "y": 500200, "alt": 8000, "speed": 211,
                      "ETA": 673, "ETA_locked": False, "speed_locked": True,
                      "task": {"id": "ComboTask", "params": {"tasks": {}}}},
                "3": {"x": 100300, "y": 500400, "alt": 8100, "speed": 210,
                      "task": {"id": "ComboTask", "params": {}}},
            },
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source.miz"
            with zipfile.ZipFile(source, "w") as archive:
                archive.writestr("mission", mission)
                archive.writestr("l10n/DEFAULT/briefing.txt", b"original briefing")
                archive.writestr("options", b"options = {difficulty={fuel=true}}")
                archive.writestr("binary-asset", b"\x00\xff\x13original")
            source_bytes = source.read_bytes()
            kwargs = {"aft_m": 65, "below_m": 18, "receiver_speed_delta_mps": -6}
            base = prepare(source, root / "default.miz", **kwargs)
            explicit_none = prepare(source, root / "none.miz", tanker_leg_m=None, **kwargs)
            self.assertEqual(base["tanker_route"], original_route)
            self.assertEqual(base["output_sha256"], explicit_none["output_sha256"])
            self.assertNotIn("tanker_leg_m", base)
            self.assertNotIn("original_tanker_route", base)
            with zipfile.ZipFile(root / "default.miz") as archive:
                base_mission = archive.read("mission").decode()
            for leg in (20_000, 28_000.0, 80_000):
                with self.subTest(tanker_leg_m=leg):
                    output = root / f"leg-{leg}.miz"
                    metadata = prepare(source, output, tanker_leg_m=leg, **kwargs)
                    self.assertEqual(metadata["tanker_leg_m"], leg)
                    self.assertEqual(metadata["original_tanker_route"], original_route)
                    expected_route = copy.deepcopy(original_route)
                    expected_route["points"]["2"]["x"] = 100 + leg * math.cos(.7)
                    expected_route["points"]["2"]["y"] = 200 + leg * math.sin(.7)
                    changed_point = metadata["tanker_route"]["points"]["2"]
                    for axis in ("x", "y"):
                        self.assertAlmostEqual(changed_point[axis],
                                               expected_route["points"]["2"][axis], places=7)
                        expected_route["points"]["2"][axis] = changed_point[axis]
                    self.assertEqual(metadata["tanker_route"], expected_route)
                    # All remaining output metadata, including receiver state,
                    # weather and start time, must be identical to the old fixture.
                    excluded = {"output", "output_sha256", "tanker_route",
                                "tanker_leg_m", "original_tanker_route"}
                    self.assertEqual({k: v for k, v in metadata.items() if k not in excluded},
                                     {k: v for k, v in base.items() if k not in excluded})
                    receiver = metadata["receiver"]
                    self.assertAlmostEqual(receiver["x"], 100-65*math.cos(.7))
                    self.assertAlmostEqual(receiver["y"], 200-65*math.sin(.7))
                    self.assertEqual(receiver["alt"], 7982)
                    self.assertEqual(receiver["speed"], 205)
                    self.assertEqual(receiver["Radio"]["1"]["channels"]["1"], 305)
                    self.assertEqual(receiver["payload"], {"fuel": 1949, "pylons": {}})
                    self.assertEqual(json.loads(output.with_suffix(".json").read_text()), metadata)
                    with zipfile.ZipFile(source) as source_zip, zipfile.ZipFile(output) as result:
                        self.assertEqual(source_zip.namelist(), result.namelist())
                        for name in source_zip.namelist():
                            if name != "mission":
                                self.assertEqual(source_zip.read(name), result.read(name))
                        # Revert exactly the two changed numeric tokens and prove
                        # the entire mission, including unreported group settings,
                        # is identical to the default output.
                        actual_mission = result.read("mission").decode()
                    for axis in ("x", "y"):
                        pattern = rf'\["{axis}"\]=(-?[0-9.eE+-]+)(?=[,}}])'
                        matches = [match for match in re.finditer(pattern, actual_mission)
                                   if math.isclose(float(match[1]), changed_point[axis],
                                                   rel_tol=0, abs_tol=1e-7)]
                        self.assertEqual(len(matches), 1)
                        match = matches[0]
                        previous = str(original_route["points"]["2"][axis])
                        actual_mission = (actual_mission[:match.start(1)] + previous
                                          + actual_mission[match.end(1):])
                    self.assertEqual(actual_mission, base_mission)
                    self.assertEqual(source.read_bytes(), source_bytes)

    @unittest.skipUnless(shutil.which("texlua"), "texlua required for the trusted mission fixture")
    def test_direction_and_exclusive_receiver_without_changing_source_or_assets(self):
        mission = b'''mission = {
          theatre="Test", weather={wind={atGround={speed=2}}},
          coalition={blue={country={{plane={group={
            {name="Player", units={{name="Player",unitId=1,type="F-16C_50",skill="Player"},
                                   {name="Wingman",unitId=2,type="F-16C_50",skill="High"}},
             route={points={{},{x=0,y=0}}}},
            {name="Tanker", units={{name="Tanker",unitId=3,type="KC-135",skill="High",
                                    x=100,y=200,alt=8000,heading=.7,speed=211}},route={points={}}},
            {name="Other receiver", units={{name="AI",unitId=4,type="F-16C_50",skill="High",
                                            x=50,y=200}}},
            {name="Distant receiver", units={{name="Far",unitId=5,type="F-16C_50",skill="High",
                                              x=90000,y=200}}}
          }}}}}}
        }'''
        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory) / "source.miz", Path(directory) / "practice.miz"
            with zipfile.ZipFile(source, "w") as archive:
                archive.writestr("mission", mission)
                archive.writestr("asset.txt", b"unchanged")
            before = source.read_bytes()
            metadata = prepare(source, output)
            self.assertEqual(source.read_bytes(), before)
            slower = prepare(source, Path(directory)/"slower.miz", below_m=18,
                             receiver_speed_delta_mps=-6)
            self.assertEqual(slower["receiver"]["speed"], 205)
            self.assertEqual(slower["tanker"]["speed"], 211)
            self.assertEqual(slower["receiver_route"]["points"]["1"]["speed"], 205)
            self.assertEqual(slower["receiver_route"]["points"]["2"]["speed"], 205)
            self.assertEqual(slower["tanker_route"], metadata["tanker_route"])
            self.assertEqual(slower["weather"], metadata["weather"])
            self.assertEqual(slower["receiver_speed_delta_mps"], -6)
            self.assertEqual(source.read_bytes(), before)
            with zipfile.ZipFile(output) as archive:
                self.assertEqual(archive.read("asset.txt"), b"unchanged")
                text = archive.read("mission").decode()
            self.assertNotIn('name"]="Wingman"', text)
            self.assertNotIn('name"]="Other receiver"', text)
            self.assertIn('name"]="Distant receiver"', text)
            self.assertEqual(metadata["removed_receiver_groups"], {"1": "Other receiver"})
            self.assertIs(metadata["forced_options"]["fuel"], False)
            points = metadata["receiver_route"]["points"]
            first, second = points["1"], points["2"]
            self.assertAlmostEqual(math.atan2(second["y"]-first["y"], second["x"]-first["x"]), .7)
            with self.assertRaisesRegex(ValueError, "overwrite"):
                prepare(source, output)
            distant = prepare(source, Path(directory)/"distant.miz", aft_m=130)
            self.assertEqual(distant["initial_offset_m"], {"aft": 130, "below": 12})
            self.assertAlmostEqual(distant["receiver"]["x"], 100-130*math.cos(.7))
            self.assertAlmostEqual(distant["receiver"]["y"], 200-130*math.sin(.7))
            self.assertEqual(source.read_bytes(), before)

    def test_invalid_staging_offsets_are_rejected_before_writing(self):
        for values in ({"aft_m": 10}, {"aft_m": 201}, {"below_m": 1},
                       {"aft_m": float("nan")}, {"below_m": True},
                       {"receiver_speed_delta_mps": float("nan")},
                       {"receiver_speed_delta_mps": -11}, {"receiver_speed_delta_mps": 11},
                       {"receiver_speed_delta_mps": True}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                prepare(Path("missing.miz"), Path("unused.miz"), **values)

    def test_invalid_tanker_leg_is_rejected_before_writing(self):
        for value in (True, False, float("nan"), float("inf"), -float("inf"),
                      0, 19_999.999, 80_000.001, "28000", [], complex(28000)):
            with self.subTest(tanker_leg_m=value), tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "unused.miz"
                with self.assertRaisesRegex(ValueError, "finite number within 20000..80000"):
                    prepare(Path("missing.miz"), output, tanker_leg_m=value)
                self.assertFalse(output.exists())
                self.assertFalse(output.with_suffix(".json").exists())
