from __future__ import annotations

import json
import math
import tempfile
import unittest
import zipfile
from pathlib import Path

from dcs_ai_pilot.models import Vec3
from dcs_ai_pilot.refueling import norm, sub
from dcs_ai_pilot.refueling_calibration import (
    EARTH_RADIUS_M,
    calibrate_contact_tacview,
    calibrate_contact_tacview_ai,
    load_contact_calibration,
    read_acmi,
    tanker_frame_offset,
    write_tacview_calibration,
)

LAT0, LON0 = 25.0, 54.0


def body_axes(yaw: float, pitch: float, roll: float):
    psi, theta, phi = map(math.radians, (yaw, pitch, roll))
    forward = (math.cos(theta)*math.cos(psi), math.cos(theta)*math.sin(psi), -math.sin(theta))
    right = (math.sin(phi)*math.sin(theta)*math.cos(psi)-math.cos(phi)*math.sin(psi),
             math.sin(phi)*math.sin(theta)*math.sin(psi)+math.cos(phi)*math.cos(psi),
             math.sin(phi)*math.cos(theta))
    down = (math.cos(phi)*math.sin(theta)*math.cos(psi)+math.sin(phi)*math.sin(psi),
            math.cos(phi)*math.sin(theta)*math.sin(psi)-math.sin(phi)*math.cos(psi),
            math.cos(phi)*math.cos(theta))
    return forward, right, down


def place(tanker: tuple, offset: Vec3) -> tuple[float, float, float]:
    """Inverse of tanker_frame_offset: receiver lon/lat/alt for a body-frame offset."""
    lon, lat, alt, roll, pitch, yaw = tanker
    forward, right, down = body_axes(yaw, pitch, roll)
    ned = [forward[i]*offset.x + right[i]*offset.z - down[i]*offset.y for i in range(3)]
    dlat = math.degrees(ned[0]/EARTH_RADIUS_M)
    dlon = math.degrees(ned[1]/(EARTH_RADIUS_M*math.cos(math.radians(LAT0+lat))))
    return lon+dlon, lat+dlat, alt-ned[2]


def acmi(path: Path, *, boom: Vec3, transfer=True, tanker_name="KC-135", seconds=40.0,
         jitter=0.0) -> Path:
    """Tanker updates every 0.2 s (9-field T), receiver every 0.08 s at offset times,
    alternating 6- and 5-field T updates (U/V must not overwrite attitude)."""
    lines = ["FileType=text/acmi/tacview", "FileVersion=2.2",
             f"0,ReferenceLongitude={LON0}", f"0,ReferenceLatitude={LAT0}"]
    speed, yaw, pitch = 200.0, 37.0, 4.0
    events = sorted([(k*.2, "t") for k in range(int(seconds/.2))]
                    + [(.013+k*.08, "r") for k in range(int(seconds/.08))])

    def tanker_at(t):
        roll = 5.0*math.sin(t/7)
        forward, _, _ = body_axes(yaw, 0, 0)
        north, east = forward[0]*speed*t, forward[1]*speed*t
        lat = math.degrees(north/EARTH_RADIUS_M)
        lon = math.degrees(east/(EARTH_RADIUS_M*math.cos(math.radians(LAT0))))
        return (lon, lat, 7900.0, roll, pitch, yaw)

    fuel, declared = 2000.0, set()
    for index, (t, who) in enumerate(events):
        lines.append(f"#{t:.3f}")
        tanker = tanker_at(t)
        if who == "t":
            head = "" if "t" in declared else f",Type=Air+FixedWing,Name={tanker_name},Pilot=ARCO11"
            declared.add("t")
            lines.append("a01,T=" + "|".join(f"{v:.7f}" for v in tanker[:3])
                         + f"|{tanker[3]:.2f}|{tanker[4]:.2f}|{tanker[5]:.2f}|1|2|{yaw}" + head)
            continue
        offset = Vec3(boom.x, boom.y + (jitter if index % 2 else -jitter), boom.z)
        lon, lat, alt = place(tanker, offset)
        fuel += (22.0 if transfer and 5 <= t <= 35 else -0.7)*.08
        head = "" if "r" in declared else (",Type=Air+FixedWing,Name=F-16C_50,"
                                           "Pilot=Viper 1| Test,Importance=1")
        declared.add("r")
        if index % 2:
            position = f"T={lon:.7f}|{lat:.7f}|{alt:.2f}|0.5|3.9|{yaw:.1f}"
        else:
            position = f"T={lon:.7f}|{lat:.7f}|{alt:.2f}|123.4|567.8"
        lines.append(f"b02,{position},FuelWeight={fuel:.3f}{head}")
    archive = path.with_suffix(".zip.acmi")
    with zipfile.ZipFile(archive, "w") as stream:
        stream.writestr("recording.txt.acmi", "\n".join(lines) + "\n")
    return archive


def ai_acmi(path: Path, holds: list[tuple[str, Vec3, float]]) -> Path:
    """Tanker plus AI F-16C_50 receivers (no Importance, no fuel), each sliding in
    from 60 m aft, holding ``offset`` for 20 s from ``start``, then dropping back."""
    lines = ["FileType=text/acmi/tacview", "FileVersion=2.2",
             f"0,ReferenceLongitude={LON0}", f"0,ReferenceLatitude={LAT0}"]
    speed, yaw = 200.0, 120.0
    declared = set()
    for step in range(int(80/.1)):
        t = step*.1
        forward, _, _ = body_axes(yaw, 0, 0)
        lat = math.degrees(forward[0]*speed*t/EARTH_RADIUS_M)
        lon = math.degrees(forward[1]*speed*t/(EARTH_RADIUS_M*math.cos(math.radians(LAT0))))
        tanker = (lon, lat, 7900.0, 0.0, 3.0, yaw)
        lines.append(f"#{t:.2f}")
        head = "" if "t" in declared else ",Type=Air+FixedWing,Name=KC-135,Pilot=ARCO"
        declared.add("t")
        lines.append("a01,T=" + "|".join(f"{v:.7f}" for v in tanker[:3]) + "|0|3|120" + head)
        for index, (oid, offset, start) in enumerate(holds):
            phase = t-start
            slide = 0.0 if 0 <= phase <= 20 else min(abs(phase if phase < 0 else phase-20), 40)
            where = Vec3(offset.x-slide, offset.y-slide*.2, offset.z)
            plon, plat, palt = place(tanker, where)
            head = ("" if oid in declared
                    else f",Type=Air+FixedWing,Name=F-16C_50,Pilot=Colt2{index}")
            declared.add(oid)
            lines.append(f"{oid},T={plon:.7f}|{plat:.7f}|{palt:.2f}|0|3|120{head}")
    archive = path.with_suffix(".zip.acmi")
    with zipfile.ZipFile(archive, "w") as stream:
        stream.writestr("recording.txt.acmi", "\n".join(lines) + "\n")
    return archive


class TacviewCalibrationTests(unittest.TestCase):
    def test_consistent_ai_refuelling_holds_calibrate_the_aircraft_pair(self):
        point = Vec3(-23.7, -8.2, 0.0)
        with tempfile.TemporaryDirectory() as root:
            path = ai_acmi(Path(root)/"ai", [("b01", point, 10), ("c01", point, 45)])
            result = calibrate_contact_tacview_ai([path])
            self.assertTrue(result["accepted"], result["reasons"])
            self.assertEqual(result["source_kind"], "tacview_ai_receiver")
            self.assertEqual(result["holds"], 2)
            self.assertLess(norm(sub(Vec3(**result["contact_m"]), point)), .05)

    def test_single_or_disagreeing_ai_holds_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            single = ai_acmi(Path(root)/"one", [("b01", Vec3(-23.7, -8.2, 0), 10)])
            apart = ai_acmi(Path(root)/"two", [("b01", Vec3(-23.7, -8.2, 0), 10),
                                                ("c01", Vec3(-27.0, -9.5, 1.0), 45)])
            self.assertIn("2 required", " ".join(
                calibrate_contact_tacview_ai([single])["reasons"]))
            result = calibrate_contact_tacview_ai([apart])
            self.assertFalse(result["accepted"])
            self.assertTrue(any("disagree" in reason for reason in result["reasons"]))

    def test_frame_transform_round_trips_pitched_rolled_tanker(self):
        tanker = (.01, .02, 7900.0, 12.0, 4.0, 211.0)
        for offset in (Vec3(-31.5, -9.5, .4), Vec3(-65, -12, 3), Vec3(-20, 2, -6)):
            lon, lat, alt = place(tanker, offset)
            measured = tanker_frame_offset(list(tanker), [lon, lat, alt], LAT0)
            self.assertLess(norm(sub(measured, offset)), .01)

    def test_contact_geometry_is_recovered_from_fuel_gain_beside_kc135(self):
        boom = Vec3(-31.5, -9.5, .4)
        with tempfile.TemporaryDirectory() as root:
            path = acmi(Path(root)/"replay", boom=boom)
            _, _, props, series = read_acmi(path)
            receiver = next(o for o in series if props[o]["Name"] == "F-16C_50")
            # 5-field updates carry U/V; they must not overwrite roll/pitch.
            self.assertTrue(all(abs(row[1][4]-3.9) < 1e-9 for row in series[receiver][1:]))
            result = calibrate_contact_tacview([path])
            self.assertTrue(result["accepted"], result["reasons"])
            self.assertEqual(result["scope"], "aircraft_pair")
            self.assertEqual(result["contact_intervals"], 1)
            measured = Vec3(**result["contact_m"])
            self.assertLess(norm(sub(measured, boom)), .3)
            span = result["sources"][0]["interval_spans_s"][0]
            self.assertTrue(4 <= span[0] <= 7 and 33 <= span[1] <= 36, span)

    def test_no_transfer_drogue_tanker_or_scatter_never_calibrates(self):
        boom = Vec3(-31.5, -9.5, .4)
        with tempfile.TemporaryDirectory() as root:
            cases = {"no transfer": acmi(Path(root)/"a", boom=boom, transfer=False),
                     "drogue tanker": acmi(Path(root)/"b", boom=boom, tanker_name="KC135MPRS"),
                     "spread": acmi(Path(root)/"c", boom=boom, jitter=2.5)}
            for label, path in cases.items():
                with self.subTest(label=label):
                    result = calibrate_contact_tacview([path])
                    self.assertFalse(result["accepted"])
            self.assertIsNone(calibrate_contact_tacview([cases["no transfer"]])["contact_m"])

    def test_aircraft_pair_calibration_loads_for_any_kc135_unit(self):
        boom = Vec3(-31.5, -9.5, .4)
        with tempfile.TemporaryDirectory() as root:
            path = acmi(Path(root)/"replay", boom=boom)
            output = Path(root)/"pair.json"
            self.assertTrue(write_tacview_calibration([path], output)["accepted"])
            contact, provenance = load_contact_calibration(output, tanker_id="- Arco Tanker")
            self.assertLess(norm(sub(contact, boom)), .3)
            record = json.loads(output.read_text())
            record["receiver_type"] = "F-15C"
            other = Path(root)/"other.json"
            other.write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError, "different tanker"):
                load_contact_calibration(other, tanker_id="- Arco Tanker")


if __name__ == "__main__":
    unittest.main()
