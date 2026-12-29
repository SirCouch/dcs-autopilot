"""Tests for the one-off 93rd TFS IQT (93rd-iqt-1.5.miz) autopilot package."""

from __future__ import annotations

import json
import unittest

from dcs_ai_pilot.iqt.cockpit import (
    CMD_HOTAS_WPN_REL,
    CMD_MMC_MASTER_ARM,
    DEV_HOTAS,
    DEV_MMC,
    AvionicsSequencer,
    encode_iqt_command,
    parse_avionics_from_datagram,
)
from dcs_ai_pilot.iqt.director import IqtDirector
from dcs_ai_pilot.iqt.feed import parse_iqt_relay_line
from dcs_ai_pilot.iqt.mission_data import (
    DEFAULT_IQT_MIZ,
    FLAG_A2A,
    FLAG_AGM65,
    FLAG_CBU87,
    FLAG_GBU12,
    FLAG_GBU38,
    FLAG_HARM_HTS,
    FLAG_HARM_RUK,
    FLAG_LANDING_1,
    FLAG_LANDING_2,
    FLAG_MK82SE,
    FLAG_TACAN_INTERCEPT,
    FLAG_TIMER_STOP,
    avoid_explode_zone,
    default_iqt_spec,
    load_iqt_mission,
)
from dcs_ai_pilot.iqt.simulator import IqtOfflineSimulator
from dcs_ai_pilot.iqt.weapons import ccrp_ballistics
from dcs_ai_pilot.models import AxisCommand, CockpitAction


class IqtMissionParserTests(unittest.TestCase):
    def test_load_iqt_mission_extracts_all_zones_steerpoints_and_slots(self) -> None:
        if not DEFAULT_IQT_MIZ.is_file():
            self.skipTest("93rd-iqt-1.5.miz not present")
        spec = load_iqt_mission(DEFAULT_IQT_MIZ)
        self.assertEqual(spec.theatre, "Caucasus")
        self.assertEqual(spec.iqt1_unit_id, "1")
        self.assertEqual(spec.iqt2_unit_id, "65")
        self.assertEqual(len(spec.steerpoints), 14)
        self.assertIn(1000, spec.zones)
        self.assertIn(502, spec.zones)
        self.assertIn(667, spec.zones)
        self.assertIn(670, spec.zones)
        self.assertIn("Objective-1", spec.targets)
        self.assertIn("Target3", spec.targets)
        self.assertIn("Migs", spec.targets)
        self.assertTrue(spec.targets["LGB-Target1"].moving)
        # Verify real F-16C DED steerpoint mapping (TakeOffParkingHot is dcs_wp=0,
        # so DED STPT k == DCS WP k: STPT 4 == WP4, STPT 5 == WP5, etc.).
        import math

        wp4 = spec.steerpoints[4]
        t2 = spec.targets["Target2"]
        self.assertLess(math.hypot(wp4.north_m - t2.north_m, wp4.east_m - t2.east_m), 50.0)
        wp5 = spec.steerpoints[5]
        t3 = spec.targets["Target3"]
        self.assertLess(math.hypot(wp5.north_m - t3.north_m, wp5.east_m - t3.east_m), 250.0)
        wp10 = spec.steerpoints[10]
        t9 = spec.targets["Target9"]
        self.assertLess(math.hypot(wp10.north_m - t9.north_m, wp10.east_m - t9.east_m), 20.0)

    def test_avoid_explode_zone_deflects_direct_track_toward_zone_1000(self) -> None:
        spec = default_iqt_spec()
        zone = spec.explode_zone
        # Position 6 NM north of Zone 1000 flying straight south (180 deg) into it.
        safe_hdg, deflected = avoid_explode_zone(zone.north_m + 11_000.0, zone.east_m, 180.0, zone)
        self.assertTrue(deflected)
        self.assertGreater(abs((safe_hdg - 180.0 + 180.0) % 360.0 - 180.0), 20.0)

        # Position flying straight north away from Zone 1000 is untouched.
        safe_away, deflected_away = avoid_explode_zone(
            zone.north_m + 11_000.0, zone.east_m, 0.0, zone
        )
        self.assertFalse(deflected_away)
        self.assertAlmostEqual(safe_away, 0.0, places=3)


class IqtProtocolAndFeedTests(unittest.TestCase):
    def test_encode_dcsai5_command_and_ttl_guard(self) -> None:
        pkt = encode_iqt_command(
            AxisCommand(pitch=0.1, roll=-0.2, rudder=0.0, throttle=0.8),
            session_id="0123456789abcdef",
            sequence=42,
            model_time=100.0,
            expires_model_time=100.2,
            armed=True,
            combat_action=CockpitAction(DEV_MMC, CMD_MMC_MASTER_ARM, 1.0),
        )
        text = pkt.decode("ascii")
        self.assertTrue(text.startswith("DCSAI/5|0123456789abcdef|42|"))
        self.assertTrue(text.endswith("|19|3002|1.0000"))

        with self.assertRaises(ValueError):
            encode_iqt_command(
                AxisCommand(),
                session_id="0123456789abcdef",
                sequence=43,
                model_time=100.0,
                expires_model_time=101.0,  # exceeds 0.25 s TTL
                armed=True,
            )

    def test_parse_avionics_telemetry_and_indicators(self) -> None:
        datagram = json.dumps(
            {
                "source": "DCSAIPilot",
                "kind": "telemetry",
                "version": 4,
                "sequence": 1,
                "model_time": 12.0,
                "aircraft": "F-16C_50",
                "avionics": {
                    "master_arm": 1.0,
                    "laser_arm": 1.0,
                    "left_hdpt": 0.0,
                    "right_hdpt": 1.0,
                    "lmfd": "FCR_STT_Altitude=20\nMAV_WeaponStatus=RDY",
                    "rmfd": "TGP_TrackStatus=POINT\nTGP_LaserStatus_label=L\nSMS_AG_Mav7_Handoff=C",
                    "ded": "STPT 10\nTACAN 16X",
                    "hud": "",
                },
            }
        ).encode("utf-8")
        av = parse_avionics_from_datagram(datagram)
        self.assertIsNotNone(av)
        assert av is not None
        self.assertTrue(av.is_master_arm_on)
        self.assertTrue(av.is_laser_armed)
        self.assertTrue(av.is_right_hdpt_on)
        self.assertTrue(av.fcr_locked)
        self.assertTrue(av.tgp_is_point_track)
        self.assertTrue(av.tgp_is_lasing)
        self.assertTrue(av.mav_handoff_complete)
        self.assertEqual(av.active_steerpoint, 10)

    def test_parse_iqt_relay_line(self) -> None:
        line = (
            '2026-12-26 INFO SCRIPTING: DCS_AI_PILOT_IQT|{"schema":"DCSAI_IQT/1",'
            '"model_time":123.5,"ownship_unit":"IQT-1",'
            '"flags":{"10":1,"11":1,"12":0,"1000":1},'
            '"targets":[{"group":"Migs","name":"Aerial-2-1","type":"MiG-29A",'
            '"x":-300000.0,"y":6096.0,"z":580000.0,"vx":60.0,"vy":0.0,"vz":230.0,"life":100.0}]}'
        )
        snap = parse_iqt_relay_line(line)
        self.assertIsNotNone(snap)
        assert snap is not None
        self.assertEqual(snap.ownship_unit, "IQT-1")
        self.assertTrue(snap.flag_passed(FLAG_HARM_RUK))
        self.assertTrue(snap.flag_passed(FLAG_MK82SE))
        self.assertFalse(snap.flag_passed(FLAG_HARM_HTS))
        mig = snap.primary_target("Migs")
        self.assertIsNotNone(mig)
        assert mig is not None
        self.assertEqual(mig.unit_type, "MiG-29A")

    def test_avionics_sequencer_emits_press_and_release_cleanly(self) -> None:
        seq = AvionicsSequencer()
        seq.enqueue_click("WPN REL", DEV_HOTAS, CMD_HOTAS_WPN_REL, hold_s=0.2, settle_s=0.2)
        first = seq.step(1.0)
        self.assertEqual(first, CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 1.0))
        self.assertIsNone(seq.step(1.1))
        second = seq.step(1.25)
        self.assertEqual(second, CockpitAction(DEV_HOTAS, CMD_HOTAS_WPN_REL, 0.0))
        self.assertIsNone(seq.step(1.5))
        self.assertFalse(seq.busy)

    def test_ccrp_ballistics_decreases_ttr_with_range(self) -> None:
        far = ccrp_ballistics(
            own_north_m=0.0,
            own_east_m=0.0,
            own_alt_m=4_000.0,
            ground_speed_mps=200.0,
            target_north_m=12_000.0,
            target_east_m=0.0,
            target_alt_m=10.0,
        )
        near = ccrp_ballistics(
            own_north_m=8_000.0,
            own_east_m=0.0,
            own_alt_m=4_000.0,
            ground_speed_mps=200.0,
            target_north_m=12_000.0,
            target_east_m=0.0,
            target_alt_m=10.0,
        )
        self.assertGreater(far.time_to_release_s, near.time_to_release_s)
        self.assertGreater(far.time_of_fall_s, 20.0)

    def test_closed_loop_ag_mode_and_mfd_page_detection(self) -> None:
        from dcs_ai_pilot.iqt.cockpit import DEV_MFD_LEFT, DEV_MFD_RIGHT, F16AvionicsState

        av_nav = F16AvionicsState(
            lmfd_raw="Range_Scale_Value=40|PB_Menu_Label_Black_PB_14=FCR|PB_Menu_Label_13=FLCS",
            rmfd_raw="HSD_Bearing_range=012 21|PB_Menu_Label_Black_PB_14=HSD|PB_Menu_Label_13=SMS",
        )
        self.assertFalse(av_nav.is_ag_mode)
        self.assertEqual(av_nav.mfd_active_tab_osb(DEV_MFD_LEFT), 14)
        self.assertEqual(av_nav.mfd_tab_for_page(DEV_MFD_RIGHT, "SMS"), 13)

        av_ag = F16AvionicsState(
            lmfd_raw="BLANK Table|HAD Table|RCCE Table|RESET Table",
            rmfd_raw="Text=PWR|Text=BIT|SMS_AG_Harm3=3|SMS_AG_Harm3_Selected=3|Text=A-G|INV",
        )
        self.assertTrue(av_ag.is_ag_mode)
        self.assertTrue(av_ag.mfd_is_menu(DEV_MFD_LEFT))
        self.assertFalse(av_ag.mfd_is_menu(DEV_MFD_RIGHT))


class IqtEndToEndSimulationTests(unittest.TestCase):
    def test_heavy_takeoff_rotation_and_gear_retract_throttle_guard(self) -> None:
        import math
        from dataclasses import replace as dc_replace

        from dcs_ai_pilot.mission import Runway
        from dcs_ai_pilot.models import EngineState, StoreItem, Telemetry, Vec3
        from dcs_ai_pilot.takeoff import TakeoffConfig, TakeoffExecutor

        rwy = Runway(
            airbase="Batumi",
            designator="31",
            heading_deg=305.8,
            width_m=46.0,
            length_m=2400.0,
            threshold_x_m=-356410.0,
            threshold_y_m=10.0,
            threshold_z_m=618220.0,
        )
        ex = TakeoffExecutor(
            rwy, config=TakeoffConfig(cruise_altitude_ft=14_000.0, climb_airspeed_kts=340.0)
        )
        stores = (
            StoreItem(station=3, name="AGM-88C", count=2),
            StoreItem(station=4, name="Mk-82SE", count=4),
            StoreItem(station=6, name="CBU-87", count=4),
            StoreItem(station=1, name="AIM-120C", count=4),
        )
        # Spool -> Ground Roll -> Rotation -> Initial Climb (gear still in transit at 245 KCAS).
        base = Telemetry(
            sequence=1,
            model_time=0.0,
            aircraft="F-16C_50",
            position_m=Vec3(rwy.threshold_x_m, 10.0, rwy.threshold_z_m),
            heading_rad=math.radians(305.8),
            agl_m=0.5,
            ias_mps=0.0,
            tas_mps=0.0,
            vertical_speed_mps=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            engine=EngineState(rpm_pct=80.0),
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
            stores=stores,
        )
        ex.update(base, dt=0.1)
        ex.update(dc_replace(base, sequence=2, model_time=2.5), dt=0.1)
        self.assertEqual(ex.stage, "GROUND_ROLL")
        # Hit VR and rotate: should command strong nose-up authority (>0.55) for heavy loadout.
        rot_t = dc_replace(base, sequence=3, model_time=12.0, ias_mps=95.0, tas_mps=95.0)
        ex.update(rot_t, dt=0.1)
        self.assertEqual(ex.stage, "ROTATION")
        cmd_rot = ex.update(dc_replace(rot_t, sequence=4, model_time=12.6), dt=0.6)
        self.assertGreater(cmd_rot.pitch, 0.55)
        # Positive rate liftoff with gear still down at 245 KCAS -> throttle capped <= 0.80.
        climb_t = dc_replace(
            rot_t,
            sequence=5,
            model_time=14.0,
            position_m=Vec3(rwy.threshold_x_m, 30.0, rwy.threshold_z_m),
            agl_m=20.0,
            ias_mps=126.0,
            tas_mps=126.0,
            vertical_speed_mps=8.0,
            pitch_rad=0.16,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        ex.update(climb_t, dt=0.1)
        self.assertEqual(ex.stage, "INITIAL_CLIMB")
        cmd_climb = ex.update(dc_replace(climb_t, sequence=6, model_time=14.1), dt=0.1)
        self.assertFalse(cmd_climb.gear_down)
        self.assertLessEqual(cmd_climb.throttle, 0.80)

    def test_cbu87_ccrp_trims_out_asymmetric_heading_bias_on_stpt5(self) -> None:
        import math

        from dcs_ai_pilot.iqt.weapons import CcrpBombExecutor, make_combat_flight_controller
        from dcs_ai_pilot.models import Telemetry, Vec3

        spec = default_iqt_spec()
        stpt5 = spec.steerpoints[5]
        ex = CcrpBombExecutor(
            spec,
            make_combat_flight_controller(),
            flag_id=FLAG_CBU87,
            stpt=5,
            target_group="Target3",
            store_keywords=("CBU-87",),
            attack_alt_ft=11_800.0,
            attack_speed_kts=380.0,
            drag_factor=0.24,
            ripple_presses=1,
            use_steerpoint_aim=True,
            label="CBU87",
        )
        ex.stage = "RUN_IN"
        ex._entered_t = 0.0
        ex._stage_t = 0.0
        # Simulate closed-loop 430 KTAS heading dynamics with a persistent -1.8 deg asymmetric roll
        # bias:
        # verify the critically-damped PI track trim converges cleanly to < 0.20 deg with < 0.25 deg
        # overshoot.
        brg_rad = math.radians(118.0)
        start_n = stpt5.north_m - 11.0 * 1852.0 * math.cos(brg_rad)
        start_e = stpt5.east_m - 11.0 * 1852.0 * math.sin(brg_rad)
        hdg_deg = 116.2
        t_now = 1.0
        min_err = 99.0
        for i in range(150):  # 30 seconds at dt=0.2s
            hdg_rad = math.radians(hdg_deg)
            tel = Telemetry(
                sequence=i + 1,
                model_time=t_now,
                aircraft="F-16C_50",
                position_m=Vec3(start_n, 3_600.0, start_e),
                heading_rad=hdg_rad,
                pitch_rad=0.0,
                bank_rad=0.0,
                ias_mps=195.0,
                tas_mps=221.0,
                vertical_speed_mps=0.0,
                agl_m=3_580.0,
                velocity_mps=Vec3(221.0 * math.cos(hdg_rad), 0.0, 221.0 * math.sin(hdg_rad)),
            )
            res = ex.update(tel, None, None, dt=0.2)
            # Plant: actual heading responds to commanded roll minus persistent -1.8 deg asymmetric
            # wing torque.
            eff_bank_deg = (res.command.roll / 0.85) * (180.0 / math.pi) - 1.8 * 1.45
            hdg_deg = (hdg_deg + (9.80665 / 221.0) * eff_bank_deg * 0.2) % 360.0
            start_n += 221.0 * math.cos(math.radians(hdg_deg)) * 0.2
            start_e += 221.0 * math.sin(math.radians(hdg_deg)) * 0.2
            brg_now = (
                math.degrees(math.atan2(stpt5.east_m - start_e, stpt5.north_m - start_n)) % 360.0
            )
            err_now = (brg_now - hdg_deg + 540.0) % 360.0 - 180.0
            min_err = min(min_err, err_now)
            t_now += 0.2
        self.assertLess(abs(err_now), 0.20, f"Final track error {err_now:+.3f} deg too large")
        self.assertGreater(min_err, -0.30, f"Overshoot {min_err:+.3f} deg exceeded damped bound")

    def test_harm_ruk_wings_level_gate_and_a2a_crank_pump_egress(self) -> None:
        import math

        from dcs_ai_pilot.iqt.cockpit import F16AvionicsState
        from dcs_ai_pilot.iqt.weapons import (
            A2AInterceptExecutor,
            HarmRukExecutor,
            make_combat_flight_controller,
        )
        from dcs_ai_pilot.models import Telemetry, Vec3

        spec = default_iqt_spec()
        cs = spec.targets["Objective-1"]
        harm = HarmRukExecutor(spec, make_combat_flight_controller())
        harm.stage = "INGRESS"
        harm._entered_t = 0.0
        harm._stage_t = 0.0
        # 15.0 NM south of Clam Shell (right at WP3), aligned in heading, but banked -10 deg -> must
        # NOT fire yet.
        pos = Vec3(cs.north_m - 15.0 * 1852.0, 1_585.0, cs.east_m)
        tel_banked = Telemetry(
            sequence=1,
            model_time=10.0,
            aircraft="F-16C_50",
            position_m=pos,
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=math.radians(-10.0),
            ias_mps=210.0,
            tas_mps=235.0,
            vertical_speed_mps=0.0,
            agl_m=2_250.0,
        )
        res_banked = harm.update(tel_banked, None, None, dt=0.1)
        self.assertEqual(res_banked.stage, "INGRESS")
        # Once wings level -> fires cleanly.
        tel_level = Telemetry(
            sequence=2,
            model_time=10.5,
            aircraft="F-16C_50",
            position_m=pos,
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=math.radians(-1.0),
            ias_mps=210.0,
            tas_mps=235.0,
            vertical_speed_mps=0.0,
            agl_m=2_250.0,
        )
        res_level = harm.update(tel_level, None, None, dt=0.1)
        self.assertEqual(res_level.stage, "FIRE")

        # A2A closed-loop TWS cycle (VSR -> OSB 2) and antenna elevation centering (47k-95k ->
        # DOWN).
        a2a_fcr = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_fcr.stage = "INTERCEPT"
        a2a_fcr._entered_t = 0.0
        a2a_fcr._stage_t = 0.0
        tel_a2a = Telemetry(
            sequence=3,
            model_time=119.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 6_000.0, 620_000.0),
            heading_rad=math.radians(270.0),
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=220.0,
            tas_mps=295.0,
            vertical_speed_mps=0.0,
            agl_m=5_900.0,
        )
        av_vsr = F16AvionicsState(lmfd_raw="Text=VSR|Min_Search_Altitude=47|Max_Search_Altitude=95")
        res_vsr = a2a_fcr.update(tel_a2a, av_vsr, None, dt=0.1)
        self.assertIsNotNone(res_vsr.command.cockpit_action)
        self.assertEqual(res_vsr.command.cockpit_action.command, 3002)  # OSB 2 -> TWS

        a2a_elev = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_elev.stage = "INTERCEPT"
        a2a_elev._entered_t = 0.0
        a2a_elev._stage_t = 0.0
        av_high = F16AvionicsState(
            lmfd_raw="Text=TWS|Min_Search_Altitude=47|Max_Search_Altitude=95"
        )
        res_elev = a2a_elev.update(tel_a2a, av_high, None, dt=0.1)
        self.assertIsNotNone(res_elev.command.cockpit_action)
        self.assertEqual(res_elev.command.cockpit_action.command, 3034)  # ANT_ELEV_DOWN

        # Verify TWS Dual Target Track steps bug to MiG #2 via TMS Right (3013) in SALVO_WAIT
        # and fires Fox 3 #2 once the TWS bug switches to Target #2's signature (alt 32 -> 22).
        a2a_dtt = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_dtt.stage = "SALVO_WAIT"
        a2a_dtt._entered_t = 0.0
        a2a_dtt._stage_t = 118.0
        a2a_dtt._shots_fired = 1
        a2a_dtt._shot1_bug_sig = "32|255"
        res_dtt = a2a_dtt.update(
            tel_a2a,
            F16AvionicsState(
                lmfd_raw="Text=TWS|FCR_STT_Altitude=32|FCR_STT_Cas=610|FCR_Bearing_range=255 29"
            ),
            None,
            dt=0.1,
        )
        self.assertIsNotNone(res_dtt.command.cockpit_action)
        self.assertEqual(
            res_dtt.command.cockpit_action.command, 3013
        )  # TMS Right -> step to MiG #2
        # Step sequencer through press+release, then verify Fox 3 #2 fires once MiG #2 (alt 22) is
        # bugged.
        a2a_dtt.seq.clear()
        tel_in_rng = Telemetry(
            sequence=4,
            model_time=119.5,
            aircraft="F-16C_50",
            position_m=Vec3(-306_530.0, 6_500.0, 557_659.0 + 14.0 * 1852.0),
            heading_rad=math.radians(270.0),
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=230.0,
            tas_mps=305.0,
            vertical_speed_mps=0.0,
            agl_m=6_400.0,
        )
        res_fox2 = a2a_dtt.update(
            tel_in_rng,
            F16AvionicsState(
                lmfd_raw="Text=TWS|FCR_STT_Altitude=22|FCR_STT_Cas=580|FCR_Bearing_range=260 15"
            ),
            None,
            dt=0.1,
        )
        self.assertEqual(res_fox2.stage, "FOX3")

        # A2A CRANK stays in CRANK while DLZ_PostLaunchTOF=A10, then transitions to PUMP on Pitbull
        # T10.
        a2a = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a.stage = "CRANK"
        a2a._entered_t = 0.0
        a2a._stage_t = 110.0
        a2a._shots_fired = 2
        res_wait = a2a.update(
            tel_a2a, F16AvionicsState(lmfd_raw="DLZ_PostLaunchTOF=A10"), None, dt=0.1
        )
        self.assertEqual(res_wait.stage, "CRANK")
        res_pump = a2a.update(
            tel_a2a, F16AvionicsState(lmfd_raw="DLZ_PostLaunchTOF=T10"), None, dt=0.1
        )
        self.assertEqual(res_pump.stage, "PUMP")

        # After Flag 14 passes, if a surviving MiG-29 wingman is within 18 NM, stay in EGRESS cold
        # (do not turn SW into its R-60/R-73 WEZ); complete once >= 18 NM clear.
        from dcs_ai_pilot.iqt.feed import IqtMissionSnapshot, IqtTargetUnit

        snap_close = IqtMissionSnapshot(
            model_time=120.0,
            ownship_unit="IQT-1",
            flags={FLAG_A2A: 1},
            targets=(
                IqtTargetUnit(
                    name="Aerial-2-2",
                    group="Migs",
                    unit_type="MiG-29A",
                    north_m=-297_000.0,
                    east_m=620_000.0 - 8.0 * 1852.0,
                    alt_m=6_000.0,
                    life=100.0,
                ),
            ),
        )
        res_egress = a2a.update(tel_a2a, None, snap_close, dt=0.1)
        self.assertEqual(res_egress.stage, "EGRESS")
        self.assertFalse(res_egress.complete)
        snap_clear = IqtMissionSnapshot(
            model_time=150.0,
            ownship_unit="IQT-1",
            flags={FLAG_A2A: 1},
            targets=(
                IqtTargetUnit(
                    name="Aerial-2-2",
                    group="Migs",
                    unit_type="MiG-29A",
                    north_m=-297_000.0,
                    east_m=620_000.0 - 32.0 * 1852.0,
                    alt_m=6_000.0,
                    life=100.0,
                ),
            ),
        )
        res_done = a2a.update(tel_a2a, None, snap_clear, dt=0.1)
        self.assertTrue(res_done.complete)

        # Dry MIL-power fuel endurance guard: safe_fly_directive caps throttle <= 0.80 by default.
        from dcs_ai_pilot.iqt.weapons import safe_fly_directive

        cmd_mil = safe_fly_directive(
            make_combat_flight_controller(),
            tel_a2a,
            spec,
            heading_deg=270.0,
            altitude_ft=25_000.0,
            airspeed_kts=500.0,
            rationale="cruise fuel guard",
            dt=0.2,
        )
        self.assertLessEqual(cmd_mil.throttle, 0.80)

    def test_countermeasures_dispense_only_for_guiding_missiles_by_guidance_type(self) -> None:
        from dcs_ai_pilot.iqt.cockpit import (
            CMD_CMDS_CH_EXP,
            CMD_CMDS_FL_EXP,
            CMD_HOTAS_CMS_LEFT,
            DEV_CMDS,
            DEV_HOTAS,
        )
        from dcs_ai_pilot.iqt.feed import IqtMissileThreat, IqtMissionSnapshot, parse_iqt_relay_line
        from dcs_ai_pilot.iqt.weapons import HarmHtsExecutor, make_combat_flight_controller

        # Verify relay parser parses threats cleanly.
        parsed = parse_iqt_relay_line(
            '2026 INFO SCRIPTING: DCS_AI_PILOT_IQT|{"schema":"DCSAI_IQT/1","model_time":12.5,'
            '"ownship_unit":"IQT-1","flags":{"10":1},"targets":[],'
            '"threats":[{"guidance":"rf","dist_m":9500,"closing_mps":620,"name":"P_27P"}]}'
        )
        self.assertIsNotNone(parsed)
        assert parsed is not None
        self.assertTrue(parsed.rf_missile_guiding)
        self.assertFalse(parsed.ir_missile_guiding)

        ex = HarmHtsExecutor(default_iqt_spec(), make_combat_flight_controller())
        # No threat -> zero countermeasure actions.
        snap_none = IqtMissionSnapshot(
            model_time=10.0, ownship_unit="IQT-1", flags={}, targets=(), threats=()
        )
        ir_flag, act_none = ex._defensive_countermeasure(snap_none, 10.0)
        self.assertFalse(ir_flag)
        self.assertIsNone(act_none)

        # RF missile guiding -> disables flares, enables chaff, clicks CMS LEFT (MAN 6 = 1 chaff).
        snap_rf = IqtMissionSnapshot(
            model_time=20.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(),
            threats=(
                IqtMissileThreat(guidance="rf", dist_m=11_000.0, closing_mps=650.0, name="P_27P"),
            ),
        )
        actions_rf = []
        t = 20.0
        for _ in range(12):
            ir_f, act = ex._defensive_countermeasure(snap_rf, t)
            self.assertFalse(ir_f)
            if act is not None:
                actions_rf.append((act.device, act.command, act.value))
            t += 0.15
        self.assertIn((DEV_CMDS, CMD_CMDS_FL_EXP, 0.0), actions_rf)
        self.assertIn((DEV_CMDS, CMD_CMDS_CH_EXP, 1.0), actions_rf)
        self.assertIn((DEV_HOTAS, CMD_HOTAS_CMS_LEFT, -1.0), actions_rf)

        # IR missile guiding -> disables chaff, enables flares, clicks CMS LEFT (MAN 6 = 1 flare).
        snap_ir = IqtMissionSnapshot(
            model_time=30.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(),
            threats=(
                IqtMissileThreat(guidance="ir", dist_m=3_500.0, closing_mps=480.0, name="P_60"),
            ),
        )
        actions_ir = []
        t = 30.0
        for _ in range(12):
            ir_f, act = ex._defensive_countermeasure(snap_ir, t)
            self.assertTrue(ir_f)
            if act is not None:
                actions_ir.append((act.device, act.command, act.value))
            t += 0.15
        self.assertIn((DEV_CMDS, CMD_CMDS_CH_EXP, 0.0), actions_ir)
        self.assertIn((DEV_CMDS, CMD_CMDS_FL_EXP, 1.0), actions_ir)
        self.assertIn((DEV_HOTAS, CMD_HOTAS_CMS_LEFT, -1.0), actions_ir)

    def test_combat_bank_guard_and_tws_dtt_reopen_and_rf_pump(self) -> None:
        import math

        from dcs_ai_pilot.iqt.cockpit import CMD_HOTAS_TMS_DOWN, DEV_HOTAS, F16AvionicsState
        from dcs_ai_pilot.iqt.feed import (
            IqtMissileThreat,
            IqtMissionSnapshot,
            IqtTargetUnit,
        )
        from dcs_ai_pilot.iqt.weapons import A2AInterceptExecutor, make_combat_flight_controller
        from dcs_ai_pilot.models import AxisCommand, Telemetry, Vec3
        from dcs_ai_pilot.safety import SafetyGate

        gate = SafetyGate(max_bank_guard_deg=72.0)
        tel_65 = Telemetry(
            sequence=1,
            model_time=10.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 8_000.0, 620_000.0),
            heading_rad=math.radians(90.0),
            pitch_rad=0.0,
            bank_rad=math.radians(65.0),
            ias_mps=200.0,
            tas_mps=260.0,
            vertical_speed_mps=0.0,
            agl_m=7_500.0,
        )
        cmd_65 = gate.guard_axes(tel_65, AxisCommand(roll=0.4, pitch=0.1, throttle=0.8))
        self.assertGreater(
            cmd_65.roll, 0.0, "65 deg combat bank should not trigger opposite roll clamp"
        )

        tel_76 = Telemetry(
            sequence=2,
            model_time=10.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 8_000.0, 620_000.0),
            heading_rad=math.radians(90.0),
            pitch_rad=0.0,
            bank_rad=math.radians(76.0),
            ias_mps=200.0,
            tas_mps=260.0,
            vertical_speed_mps=0.0,
            agl_m=7_500.0,
        )
        cmd_76 = gate.guard_axes(tel_76, AxisCommand(roll=0.4, pitch=0.1, throttle=0.8))
        self.assertLessEqual(
            cmd_76.roll, -0.75, "76 deg bank must still trigger opposite roll guard"
        )

        spec = default_iqt_spec()
        a2a = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a.stage = "INTERCEPT"
        a2a._entered_t = 0.0
        a2a._stage_t = 0.0
        a2a._first_bug_sig = "28|1"
        a2a._dtt_probe_sent = True
        a2a._last_tms_t = 10.0

        tel = Telemetry(
            sequence=3,
            model_time=13.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 9_000.0, 620_000.0),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=230.0,
            tas_mps=310.0,
            vertical_speed_mps=0.0,
            agl_m=8_500.0,
        )
        snap_two = IqtMissionSnapshot(
            model_time=13.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(
                IqtTargetUnit(
                    group="Migs",
                    name="MiG-1",
                    unit_type="MiG-29A",
                    north_m=-297_000.0 + 23.0 * 1852.0,
                    alt_m=9_500.0,
                    east_m=620_000.0,
                    life=100.0,
                ),
                IqtTargetUnit(
                    group="Migs",
                    name="MiG-2",
                    unit_type="MiG-29A",
                    north_m=-297_000.0 + 24.0 * 1852.0,
                    alt_m=8_500.0,
                    east_m=621_000.0,
                    life=100.0,
                ),
            ),
        )
        av_one_locked = F16AvionicsState(
            lmfd_raw=(
                "Text=TWS|FCR_STT_Altitude=28|FCR_STT_Cas=580|"
                "FCR_Bearing_range=001 23|Min_Search_Altitude=20|Max_Search_Altitude=38"
            ),
        )
        res_reset = a2a.update(tel, av_one_locked, snap_two, dt=0.2)
        self.assertTrue(a2a._dtt_reset_done)
        self.assertEqual(a2a._dtt_reset_count, 1)
        self.assertIsNotNone(res_reset.command.cockpit_action)
        assert res_reset.command.cockpit_action is not None
        self.assertEqual(res_reset.command.cockpit_action.device, DEV_HOTAS)
        self.assertEqual(res_reset.command.cockpit_action.command, CMD_HOTAS_TMS_DOWN)
        # Verify double TMS Down is enqueued (ED Guide p. 384: 1st rejects bug, 2nd downgrades
        # System Tracks).
        remaining_cmds = [step.action.command for step in a2a.seq._queue if step.action is not None]
        self.assertGreaterEqual(remaining_cmds.count(CMD_HOTAS_TMS_DOWN), 2)

        # Verify _bugs_differ detects two targets even at the SAME altitude via bearing/range
        # separation,
        # and normal range closure on a single target without a recent TMS Right probe does NOT fake
        # DTT!
        self.assertTrue(A2AInterceptExecutor._bugs_differ("29|255|25", "29|251|29"))
        self.assertTrue(A2AInterceptExecutor._bugs_differ("29|255|25", "23|255|25"))
        self.assertFalse(A2AInterceptExecutor._bugs_differ("29|255|25", "29|254|24"))
        a2a_no_fp = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_no_fp.stage = "INTERCEPT"
        a2a_no_fp._entered_t = 0.0
        a2a_no_fp._stage_t = 0.0
        a2a_no_fp._first_bug_sig = "29|001|30"
        a2a_no_fp._last_tms_t = 12.5
        a2a_no_fp.update(
            tel,
            F16AvionicsState(
                lmfd_raw=(
                    "Text=TWS|FCR_STT_Altitude=29|FCR_Bearing_range=001 26|"
                    "Min_Search_Altitude=20|Max_Search_Altitude=38"
                )
            ),
            snap_two,
            dt=0.2,
        )
        self.assertFalse(
            a2a_no_fp._dtt_hooked, "Range closure on a single target must not fake DTT"
        )

        # In CRANK, an incoming RF missile inside 12 km after >= 8s triggers immediate PUMP.
        a2a.stage = "CRANK"
        a2a._stage_t = 100.0
        tel_crank = Telemetry(
            sequence=4,
            model_time=109.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 9_000.0, 620_000.0),
            heading_rad=math.radians(22.0),
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=230.0,
            tas_mps=310.0,
            vertical_speed_mps=0.0,
            agl_m=8_500.0,
        )
        snap_rf_close = IqtMissionSnapshot(
            model_time=109.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(
                IqtTargetUnit(
                    group="Migs",
                    name="MiG-1",
                    unit_type="MiG-29A",
                    north_m=-297_000.0 + 16.0 * 1852.0,
                    alt_m=9_500.0,
                    east_m=620_000.0,
                    life=100.0,
                ),
            ),
            threats=(
                IqtMissileThreat(guidance="rf", dist_m=11_500.0, closing_mps=650.0, name="P_27P"),
            ),
        )
        res_pump = a2a.update(tel_crank, av_one_locked, snap_rf_close, dt=0.2)
        self.assertEqual(res_pump.stage, "PUMP")

        # Verify long-range A3 azimuth filtering (OSB 18) at 35 NM and early 26.5 NM AIM-120C launch
        # when DTT hooked.
        from dcs_ai_pilot.iqt.cockpit import DEV_MFD_LEFT, mfd_osb_cmd

        a2a_bvr = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_bvr.stage = "INTERCEPT"
        a2a_bvr._entered_t = 0.0
        a2a_bvr._stage_t = 0.0
        snap_35 = IqtMissionSnapshot(
            model_time=50.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(
                IqtTargetUnit(
                    "Migs",
                    "MiG-1",
                    "MiG-29A",
                    -297_000.0 + 35.0 * 1852.0,
                    9_500.0,
                    620_000.0,
                    life=100.0,
                ),
                IqtTargetUnit(
                    "Migs",
                    "MiG-2",
                    "MiG-29A",
                    -297_000.0 + 36.0 * 1852.0,
                    8_500.0,
                    621_000.0,
                    life=100.0,
                ),
            ),
        )
        av_a6 = F16AvionicsState(
            lmfd_raw="Text=TWS|Range_Scale_Value=40|A=6|Min_Search_Altitude=18|Max_Search_Altitude=42",
        )
        res_a3 = a2a_bvr.update(tel, av_a6, snap_35, dt=0.2)
        self.assertIsNotNone(res_a3.command.cockpit_action)
        assert res_a3.command.cockpit_action is not None
        self.assertEqual(res_a3.command.cockpit_action.device, DEV_MFD_LEFT)
        self.assertEqual(res_a3.command.cockpit_action.command, mfd_osb_cmd(18))

        # Once both targets are hooked (dtt=True), shoots AIM-120C early at 26.5 NM (10 NM outside
        # R-27R range!).
        a2a_bvr.seq.clear()
        a2a_bvr._dtt_hooked = True
        snap_26 = IqtMissionSnapshot(
            model_time=60.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(
                IqtTargetUnit(
                    "Migs",
                    "MiG-1",
                    "MiG-29A",
                    -297_000.0 + 26.5 * 1852.0,
                    9_500.0,
                    620_000.0,
                    life=100.0,
                ),
                IqtTargetUnit(
                    "Migs",
                    "MiG-2",
                    "MiG-29A",
                    -297_000.0 + 27.0 * 1852.0,
                    8_500.0,
                    621_000.0,
                    life=100.0,
                ),
            ),
        )
        res_fox = a2a_bvr.update(tel, av_one_locked, snap_26, dt=0.2)
        self.assertEqual(res_fox.stage, "FOX3")

        # In PUMP after 25s with 0 AMRAAMs left and a surviving MiG-29A at 12 NM -> MUST NOT return
        # DONE
        # (must keep extending supersonic cold until >= 30 NM clear so TACAN turn never presents our
        # tail!).
        a2a_pump = A2AInterceptExecutor(spec, make_combat_flight_controller())
        a2a_pump.stage = "PUMP"
        a2a_pump._entered_t = 0.0
        a2a_pump._stage_t = 100.0
        a2a_pump._shots_fired = 2
        snap_close_mig = IqtMissionSnapshot(
            model_time=130.0,
            ownship_unit="IQT-1",
            flags={},
            targets=(
                IqtTargetUnit(
                    group="Migs",
                    name="Aerial-2-1",
                    unit_type="MiG-29A",
                    north_m=-297_000.0,
                    east_m=620_000.0 - 12.0 * 1852.0,
                    alt_m=6_000.0,
                    life=16.0,
                ),
            ),
        )
        tel_winchester = Telemetry(
            sequence=20,
            model_time=130.0,
            aircraft="F-16C_50",
            position_m=Vec3(-297_000.0, 8_600.0, 620_000.0),
            heading_rad=math.radians(90.0),
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=240.0,
            tas_mps=350.0,
            vertical_speed_mps=0.0,
            agl_m=8_500.0,
            stores=(),
        )
        res_keep_cold = a2a_pump.update(tel_winchester, None, snap_close_mig, dt=0.2)
        self.assertEqual(res_keep_cold.stage, "PUMP")
        self.assertFalse(res_keep_cold.complete)
        self.assertIn("surviving MiG-29A", res_keep_cold.reason)
        res_keep_cold_2 = a2a_pump.update(tel_winchester, None, snap_close_mig, dt=0.5)
        self.assertGreater(res_keep_cold_2.command.throttle, 0.80)

    def test_sortie2_prepower_and_closed_loop_right_mfd_sms(self) -> None:
        from dcs_ai_pilot.iqt.cockpit import DEV_MFD_RIGHT, F16AvionicsState, mfd_osb_cmd
        from dcs_ai_pilot.iqt.weapons import Sortie2PrepowerExecutor, make_combat_flight_controller

        pre = Sortie2PrepowerExecutor(default_iqt_spec(), make_combat_flight_controller())
        # Step 1: On Right MFD SMS showing GBU-12 -> should cycle OSB 6 looking for GBU-38.
        av_gb12 = F16AvionicsState(rmfd_raw="Text=A-G|SMS_AG_BOMB=GB12")
        done, act, _ = pre.step_prepower(av_gb12, 10.0)
        self.assertFalse(done)
        self.assertIsNotNone(act)
        assert act is not None
        self.assertEqual(act.device, DEV_MFD_RIGHT)
        self.assertEqual(act.command, mfd_osb_cmd(6))

        # Step 2: Once Right MFD shows GBU-38 with PWR OFF -> should click OSB 7 (PWR ON).
        pre.seq.clear()
        av_gb38_off = F16AvionicsState(rmfd_raw="Text=A-G|SMS_AG_JDAM=GB38|PWR OFF")
        done, act, _ = pre.step_prepower(av_gb38_off, 12.0)
        self.assertFalse(done)
        self.assertIsNotNone(act)
        assert act is not None
        self.assertEqual(act.device, DEV_MFD_RIGHT)
        self.assertEqual(act.command, mfd_osb_cmd(7))

        # Step 3: Once Right MFD shows GBU-38 ALN -> should advance to POWER_MAV without clicking
        # OSB 7 again.
        pre.seq.clear()
        av_gb38_aln = F16AvionicsState(rmfd_raw="Text=A-G|SMS_AG_JDAM=GB38|ALN")
        done, act, _ = pre.step_prepower(av_gb38_aln, 14.0)
        self.assertFalse(done)
        self.assertIsNone(act)
        self.assertEqual(pre.stage, "POWER_MAV")

        # Step 4: Right MFD shows AGM-65G RDY -> completes prepower immediately without clicking OSB
        # 7.
        av_mav_rdy = F16AvionicsState(rmfd_raw="Text=A-G|SMS_AG_MAV=AG65|Weapon_Status_Top=RDY")
        done, act, _ = pre.step_prepower(av_mav_rdy, 16.0)
        self.assertTrue(done)
        self.assertIsNone(act)
        self.assertEqual(pre.stage, "DONE")

        # Step 5: TGP open on Right MFD (contains Text=A-G + TGP_ZoomLevel) must NOT fool
        # _ensure_sms_weapon;
        # it must click OSB 14 (SMS tab) to switch back to SMS before cycling weapons!
        from dcs_ai_pilot.iqt.weapons import Gbu38JdamExecutor

        jdam = Gbu38JdamExecutor(default_iqt_spec(), make_combat_flight_controller())
        av_tgp_on_rmfd = F16AvionicsState(
            rmfd_raw="Text=A-G|TGP_ZoomLevel=0Z|PB_Menu_Label_Black_PB_12=TGP|PB_Menu_Label_14=SMS"
        )
        done_j, act_j = jdam._ensure_sms_weapon(
            av_tgp_on_rmfd,
            20.0,
            mfd_tokens=("GB38", "SMS_AG_JDAM"),
            power_on=True,
            mfd_device=DEV_MFD_RIGHT,
        )
        self.assertFalse(done_j)
        self.assertIsNotNone(act_j)
        assert act_j is not None
        self.assertEqual(act_j.device, DEV_MFD_RIGHT)
        self.assertEqual(act_j.command, mfd_osb_cmd(14))

        # Step 6: Verify ICP STPT DDM coordinate programming emits Chuck's Guide p.696 sequence.
        from dcs_ai_pilot.iqt.cockpit import (
            CMD_ICP_2,
            CMD_ICP_4,
            CMD_ICP_6,
            CMD_ICP_DCS_DOWN,
            CMD_ICP_ENTR,
            DEV_UFC,
        )

        seq_stpt = AvionicsSequencer()
        seq_stpt.enqueue_icp_steerpoint_coords(9, 41.9319272, 41.8634836)
        emitted = []
        t_s = 0.0
        while seq_stpt.busy:
            a = seq_stpt.step(t_s)
            if a is not None and a.value != 0.0:
                emitted.append((a.device, a.command, a.value))
            t_s += 0.1
        self.assertIn((DEV_UFC, CMD_ICP_4, 1.0), emitted)
        self.assertEqual(emitted.count((DEV_UFC, CMD_ICP_DCS_DOWN, -1.0)), 3)
        self.assertIn((DEV_UFC, CMD_ICP_2, 1.0), emitted)
        self.assertIn((DEV_UFC, CMD_ICP_6, 1.0), emitted)
        self.assertGreaterEqual(emitted.count((DEV_UFC, CMD_ICP_ENTR, 1.0)), 3)

    def test_iqt_landing_pi_centerline_lineup_and_left_base_heading(self) -> None:
        import math

        from dcs_ai_pilot.iqt.director import _fallback_batumi_runways
        from dcs_ai_pilot.iqt.landing import IqtLandingExecutor
        from dcs_ai_pilot.iqt.weapons import make_combat_flight_controller
        from dcs_ai_pilot.models import Telemetry, Vec3

        spec = default_iqt_spec()
        rwy = [e.runway for e in _fallback_batumi_runways() if e.runway.designator == "13"][0]
        ex = IqtLandingExecutor(
            rwy, spec, make_combat_flight_controller(), require_overhead_break=False
        )

        # Aircraft +320 m RIGHT of RWY 13 extended centerline at -12 km -> must command LEFT roll
        # and negative trim.
        n_pos, e_pos = ex._runway_point_ne(-12_000.0, 320.0)
        hr = rwy.heading_rad
        tel_right = Telemetry(
            sequence=1,
            model_time=10.0,
            aircraft="F-16C_50",
            position_m=Vec3(n_pos, 550.0, e_pos),
            velocity_mps=Vec3(95.0 * math.cos(hr), 0.0, 95.0 * math.sin(hr)),
            heading_rad=hr,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=95.0,
            tas_mps=97.0,
            vertical_speed_mps=0.0,
            agl_m=540.0,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        cmd = ex.update(tel_right, None, dt=0.5)
        self.assertLess(
            cmd.roll, -0.05, "Positive lateral offset must command left roll back to centerline"
        )
        self.assertLess(ex._lat_trim_deg, 0.0, "PI lateral trim must build left correction")

        # In BASE_TURN at lat=-1,200 m -> transitions cleanly to APPROACH_LINEUP without orbiting.
        ex.stage = "BASE_TURN"
        nb, eb = ex._runway_point_ne(-10_500.0, -1_200.0)
        tel_base = Telemetry(
            sequence=2,
            model_time=12.0,
            aircraft="F-16C_50",
            position_m=Vec3(nb, 500.0, eb),
            heading_rad=math.radians(215.7),
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=95.0,
            tas_mps=97.0,
            vertical_speed_mps=0.0,
            agl_m=490.0,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        ex.update(tel_base, None, dt=0.2)
        self.assertEqual(ex.stage, "APPROACH_LINEUP")

        # Asymmetric right wing stores dropping right wing +10 deg during DOWNWIND_EXTEND and
        # APPROACH_LINEUP
        # slowly learn negative (left) roll trim, and FINAL holds that frozen constant trim with
        # zero phase lag!
        ex.stage = "DOWNWIND_EXTEND"
        ex._roll_trim = 0.0
        ndw, edw = ex._runway_point_ne(-5_000.0, -3_900.0)
        dw_rad = math.radians(rwy.reciprocal_deg)
        tel_asym_dw = Telemetry(
            sequence=25,
            model_time=15.0,
            aircraft="F-16C_50",
            position_m=Vec3(ndw, 550.0, edw),
            velocity_mps=Vec3(105.0 * math.cos(dw_rad), 0.0, 105.0 * math.sin(dw_rad)),
            heading_rad=dw_rad,
            pitch_rad=0.0,
            bank_rad=math.radians(10.0),
            ias_mps=105.0,
            tas_mps=108.0,
            vertical_speed_mps=0.0,
            agl_m=540.0,
        )
        ex.update(tel_asym_dw, None, dt=1.0)
        self.assertLess(
            ex._roll_trim, -0.01, "DOWNWIND_EXTEND must pre-learn roll trim before BASE_TURN"
        )

        ex.stage = "APPROACH_LINEUP"
        ex._roll_trim = 0.0
        ex._lat_trim_deg = 0.0
        nf, ef = ex._runway_point_ne(-14_000.0, 0.0)
        tel_asym_lineup = Telemetry(
            sequence=3,
            model_time=20.0,
            aircraft="F-16C_50",
            position_m=Vec3(nf, 550.0, ef),
            velocity_mps=Vec3(90.0 * math.cos(hr), 0.0, 90.0 * math.sin(hr)),
            heading_rad=hr,
            pitch_rad=0.0,
            bank_rad=math.radians(10.0),
            ias_mps=90.0,
            tas_mps=92.0,
            vertical_speed_mps=0.0,
            agl_m=540.0,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        ex.update(tel_asym_lineup, None, dt=1.0)
        learned_trim = ex._roll_trim
        self.assertLess(
            learned_trim,
            -0.01,
            "Right-wing-down asymmetry in APPROACH_LINEUP must build left roll trim",
        )
        ex.stage = "FINAL"
        ex._final_phase = "FINAL"
        nf2, ef2 = ex._runway_point_ne(-7_000.0, 0.0)
        tel_asym_final = Telemetry(
            sequence=4,
            model_time=25.0,
            aircraft="F-16C_50",
            position_m=Vec3(nf2, 320.0, ef2),
            velocity_mps=Vec3(90.0 * math.cos(hr), -4.0, 90.0 * math.sin(hr)),
            heading_rad=hr,
            pitch_rad=0.0,
            bank_rad=math.radians(10.0),
            ias_mps=90.0,
            tas_mps=92.0,
            vertical_speed_mps=-4.0,
            agl_m=310.0,
            gear_nose=1.0,
            gear_left=1.0,
            gear_right=1.0,
        )
        cmd_asym = ex.update(tel_asym_final, None, dt=0.5)
        self.assertAlmostEqual(
            ex._roll_trim, learned_trim, places=6, msg="FINAL must hold roll trim frozen"
        )
        self.assertLess(
            cmd_asym.roll, -0.1, "FINAL must command left roll to level asymmetric right wing"
        )

    def test_agm65_repositions_when_high_retries_rail_and_switches_to_area_force_correlate(
        self,
    ) -> None:
        from dcs_ai_pilot.iqt.cockpit import DEV_MFD_LEFT, F16AvionicsState, mfd_osb_cmd
        from dcs_ai_pilot.iqt.weapons import Agm65MaverickExecutor, make_combat_flight_controller
        from dcs_ai_pilot.models import StoreItem, Telemetry, Vec3

        spec = default_iqt_spec()
        shilka = spec.steerpoints[11]
        ex = Agm65MaverickExecutor(spec, make_combat_flight_controller())
        ex.stage = "CONFIG"
        ex._entered_t = 0.0
        ex._stage_t = 0.0
        # Arriving at 8.1 NM but 15,200 ft (straight from GBU-38) -> MUST enter REPOSITION to
        # descend to 8,000 ft!
        tel_high = Telemetry(
            sequence=1,
            model_time=10.0,
            aircraft="F-16C_50",
            position_m=Vec3(shilka.north_m - 8.1 * 1852.0, 4_630.0, shilka.east_m),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=180.0,
            tas_mps=220.0,
            vertical_speed_mps=0.0,
            agl_m=4_570.0,
            stores=(StoreItem(station=7, name="AGM-65G", count=1),),
        )
        res_hi = ex.update(tel_high, None, None, dt=0.1)
        self.assertEqual(res_hi.stage, "REPOSITION")

        # In REPOSITION with WPN_OFF shown on Left MFD and AGM-65G SMS on Right MFD -> must click
        # Right MFD OSB 7 (PWR ON)!
        from dcs_ai_pilot.iqt.cockpit import DEV_MFD_RIGHT

        ex.stage = "REPOSITION"
        ex._last_mfd_step_t = -1e9
        av_wpn_off = F16AvionicsState(
            lmfd_raw="WPN_OFF_Lable_name=WPN|WPN_OFF_Label_off=OFF",
            rmfd_raw="SMS_AG_Mav7=7|Text=PRE|Text=1AG65G",
        )
        res_pwr = ex.update(tel_high, av_wpn_off, None, dt=0.1)
        self.assertIsNotNone(res_pwr.command.cockpit_action)
        assert res_pwr.command.cockpit_action is not None
        self.assertEqual(res_pwr.command.cockpit_action.device, DEV_MFD_RIGHT)
        self.assertEqual(res_pwr.command.cockpit_action.command, mfd_osb_cmd(7))
        self.assertEqual(res_pwr.stage, "REPOSITION")

        # In HANDOFF at 4.4 NM / 8,000 ft with HOC still shown -> must click Left MFD OSB 7 for AREA
        # Force Correlate!
        ex.seq.clear()
        ex.stage = "HANDOFF"
        ex._fov_zoomed = True
        ex._stpt11_updated = True
        ex._last_mfd_step_t = -1e9
        tel_5nm = Telemetry(
            sequence=2,
            model_time=20.0,
            aircraft="F-16C_50",
            position_m=Vec3(shilka.north_m - 4.4 * 1852.0, 2_440.0, shilka.east_m),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=170.0,
            tas_mps=190.0,
            vertical_speed_mps=0.0,
            agl_m=2_380.0,
            stores=(StoreItem(station=7, name="AGM-65G", count=1),),
        )
        av_hoc = F16AvionicsState(lmfd_raw="Text=HOC|MAV_WeaponStatus=RDY|Text=PRE")
        res_area = ex.update(tel_5nm, av_hoc, None, dt=0.1)
        self.assertIsNotNone(res_area.command.cockpit_action)
        assert res_area.command.cockpit_action is not None
        self.assertEqual(res_area.command.cockpit_action.device, DEV_MFD_LEFT)
        self.assertEqual(res_area.command.cockpit_action.command, mfd_osb_cmd(7))

        # In RIFLE with AGM-65G still on rail after 1.2s -> MUST return to HANDOFF (never EGRESS
        # with missile on rail)!
        ex.stage = "RIFLE"
        ex._stage_t = 25.0
        ex._initial_stores = 1.0
        ex._wpn_rel_held = True
        tel_stuck = Telemetry(
            sequence=3,
            model_time=26.2,
            aircraft="F-16C_50",
            position_m=Vec3(shilka.north_m - 4.9 * 1852.0, 2_440.0, shilka.east_m),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=170.0,
            tas_mps=190.0,
            vertical_speed_mps=0.0,
            agl_m=2_380.0,
            stores=(StoreItem(station=7, name="AGM-65G", count=1),),
        )
        res_stuck = ex.update(tel_stuck, av_hoc, None, dt=0.1)
        self.assertEqual(res_stuck.stage, "HANDOFF")
        self.assertFalse(ex._wpn_rel_held)

        # Once AGM-65G count drops to 0 -> advances cleanly to EGRESS!
        ex.stage = "RIFLE"
        ex._stage_t = 27.0
        ex._initial_stores = 1.0
        ex._wpn_rel_held = True
        tel_fired = Telemetry(
            sequence=4,
            model_time=27.3,
            aircraft="F-16C_50",
            position_m=Vec3(shilka.north_m - 4.8 * 1852.0, 2_440.0, shilka.east_m),
            heading_rad=0.0,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=170.0,
            tas_mps=190.0,
            vertical_speed_mps=0.0,
            agl_m=2_380.0,
            stores=(),
        )
        res_fired = ex.update(tel_fired, av_hoc, None, dt=0.1)
        self.assertEqual(res_fired.stage, "EGRESS")

    def test_full_two_sortie_iqt_checkride_passes_all_11_flags_offline(self) -> None:
        spec = default_iqt_spec()
        director = IqtDirector(spec, sortie_mode="both")
        sim = IqtOfflineSimulator(spec)
        result = sim.run(director, dt=0.2, max_time_s=3_000.0)

        self.assertFalse(result.exploded, f"Aircraft entered Zone 1000! Events: {result.events}")
        for fid in (
            FLAG_HARM_RUK,
            FLAG_MK82SE,
            FLAG_HARM_HTS,
            FLAG_CBU87,
            FLAG_A2A,
            FLAG_TACAN_INTERCEPT,
            FLAG_LANDING_1,
            FLAG_GBU12,
            FLAG_GBU38,
            FLAG_AGM65,
            FLAG_LANDING_2,
            FLAG_TIMER_STOP,
        ):
            self.assertEqual(
                result.flags.get(fid, 0),
                1,
                f"Flag {fid} did not pass! phase={result.phase} flags={result.flags} "
                f"visited={result.phases_visited} events={result.events}",
            )
        self.assertTrue(result.all_passed)
        self.assertEqual(result.phase, "COMPLETE")


if __name__ == "__main__":
    unittest.main()
