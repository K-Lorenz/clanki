import json
import tempfile
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock, call, patch
from urllib.error import HTTPError
from urllib.request import build_opener, ProxyHandler, Request

import cv2
import numpy as np

import calibration_web as cal
import real_robot
import roarm
import vision
from brain import Brain


class TableCameraFixture:
    """Lokaler Webtest mit synthetischem Kamerabild und ohne Gerätetreiber."""

    def __init__(self):
        self.frame = np.zeros((480, 640, 3), np.uint8)
        # Physisch vom Arm aus: fern rechts, nah rechts, nah links, fern links.
        self.corners = [[510, 85], [565, 395], [65, 390], [145, 75]]
        cv2.fillConvexPoly(self.frame, np.int32(self.corners), (149, 156, 162))
        for corner in self.corners:
            cv2.drawMarker(self.frame, corner, (30, 30, 30))
        self.robot = real_robot.RealRobot.__new__(real_robot.RealRobot)
        r = self.robot
        v = vision.Vision.__new__(vision.Vision)
        v.reload_calib()
        r._table_lock, r._detect_lock, r._arm_lock, r._vision_lock = (threading.Lock() for _ in range(4))
        r.vision_mode = "auto"
        r._vision_generation = 0
        r._table_raw = lambda: self.frame.copy()
        r._table = (v, lambda: v.rectify_table(r._table_raw()))
        r._busy_until, r.arm, r.holding, r.arm_dev = 0, "home", None, None
        r._arm_jobs, r.manual_grip, r.dropped = 0, False, False
        r._handover_lock, r._handover_motion = threading.Lock(), None
        r.base, r.v, r.w = None, 0, 0
        r.front_view, r.front_active, r.table_active = None, False, False
        r.vision_brain = None
        r.table_watchers, r.table_dets, r.table_frame, r._tools_cache = 0, [], None, None


class CalibrationWebTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "calib.json"
        self.enterContext(patch.object(vision, "CALIB", str(self.path)))
        self.enterContext(patch.object(real_robot, "PICK_OFFSET", [0., 0.]))
        self.enterContext(patch.object(real_robot, "GRIP_SIDE", [10.]))
        self.enterContext(patch.object(real_robot, "GRIP_ALONG", [0.]))
        self.enterContext(patch.dict(real_robot.ARMCAL, {"pairs": [], "arm": None, "loose": False,
                                                        "msg": ""}, clear=True))
        self.enterContext(patch.dict(real_robot.ARMTEST, {"running": False, "msg": ""}, clear=True))
        for key in ("GRAB_TABLE", "Z_GRAB", "Z_ABOVE", "Z_FLOOR"):
            self.enterContext(patch.object(roarm, key, getattr(roarm, key)))
        self.fixture = TableCameraFixture()
        self.robot = self.fixture.robot
        server = real_robot.serve(self.robot, 0, host="::1")
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.base = f"http://[::1]:{server.server_port}"
        self.opener = build_opener(ProxyHandler({}))

    def request(self, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        request = Request(self.base + path, data=data, headers={"Content-Type": "application/json"})
        try:
            return self.opener.open(request, timeout=5)
        except HTTPError as err:
            self.addCleanup(err.close)
            raise

    def api(self, path, body=None):
        with self.request(path, body) as response:
            return json.load(response)

    def legacy_profile(self):
        # V1 lief von fern rechts zuerst nach links. Dieses Profil stammt aus
        # Arm-Messungen und ist gegenüber den Armachsen leicht gedreht.
        arm = [[390, -120, -87], [150, -50, -91], [192, 94, -89], [432, 24, -86]]
        raw_old = [self.fixture.corners[i] for i in (0, 3, 2, 1)]
        arm_old = [arm[i] for i in (0, 3, 2, 1)]
        h = cv2.getPerspectiveTransform(np.float32(raw_old), np.float32(arm_old)[:, :2].copy() / 1000)
        record = {"H": h.tolist(), "pixels": raw_old, "arm_mm": arm_old, "z_table_mm": -113.,
                  "pick_offset_mm": [-4., 7.], "grip_side_mm": 11., "grip_along_mm": 8., "grab_table_mm": 12.,
                  "table_camera": {"image_size": [640, 480], "raw_pixels": raw_old, "arm_mm": arm_old,
                                   "reference_source": "manual", "curvature": 0., "mirror_x": True, "mirror_y": False,
                                   "camera_x_m": .27, "camera_y_m": -.04, "camera_height_m": 1.45, "table_height_m": .85}}
        return arm, record

    def test_existing_profiles_keep_physical_grip_and_height_after_migration(self):
        arm, legacy = self.legacy_profile()
        pixel = [301., 222.]
        for profiled in (True, False):
            with self.subTest(profiled=profiled):
                old = dict(legacy)
                if not profiled:
                    old.pop("table_camera")
                    # In diesen frühen Dateien durfte die erste Marke beliebig gewählt sein.
                    old["arm_mm"] = [old["arm_mm"][i] for i in (2, 1, 0, 3)]
                    old["pixels"] = [old["pixels"][i] for i in (2, 1, 0, 3)]
                cal.write_record(self.path, old)
                original = self.path.read_bytes()
                state = self.api("/armcal/state")
                draft = state["draft"]
                self.assertEqual(draft["version"], 2)
                self.assertEqual((draft["raw_pixels"], draft["arm_mm"]), (self.fixture.corners, arm))
                self.assertAlmostEqual(draft["table_length_mm"], 250.)
                self.assertAlmostEqual(draft["table_width_mm"], 150.)
                if profiled:
                    self.assertAlmostEqual(draft["camera_gap_m"], .60)
                else:
                    self.assertIsNone(draft["camera_gap_m"])
                xy = cv2.perspectiveTransform(np.float64([[pixel]]), np.asarray(old["H"]))[0, 0]
                expected_grip = cal.grip_target(xy * 1000, [-4., 7.], 11., 8.)
                preview = self.api("/armcal/preview", {**state, "probe_pixel": pixel})
                np.testing.assert_allclose(preview["probe"]["xy_mm"], xy * 1000)
                np.testing.assert_allclose(preview["probe"]["grip_mm"], expected_grip)
                self.assertEqual(self.path.read_bytes(), original)
                saved = self.api("/armcal/save", state)
                self.assertEqual(saved, self.api("/armcal/state"))
                stored, _ = cal.read_record(self.path)
                self.assertEqual(stored["H"], old["H"])
                self.assertEqual(stored["z_table_mm"], old["z_table_mm"])
                self.assertEqual(stored["table_camera"]["version"], 2)
                model = self.robot._table[0].table_calibration
                np.testing.assert_allclose(model.raw_to_arm(self.fixture.corners), np.array(arm)[:, :2] / 1000,
                                           atol=1e-7)
                np.testing.assert_allclose(real_robot.pick_mm(*model.raw_to_arm(pixel)), expected_grip)

    def test_post_from_old_browser_maintains_pixel_pairs_and_submitted_measurement(self):
        arm, old = self.legacy_profile()
        cal.write_record(self.path, old)
        revision = self.api("/armcal/state")["revision"]
        draft = dict(old["table_camera"], pick_offset_mm=old["pick_offset_mm"],
                     grip_side_mm=old["grip_side_mm"], grab_table_mm=old["grab_table_mm"])
        # Der alte Browser hat gerade die damals zweite (jetzt vierte) Schraube neu gemessen.
        draft["arm_mm"][1] = [435., 30., -88.]
        arm[3] = draft["arm_mm"][1]
        payload = {"revision": revision, "draft": draft, "probe_pixel": self.fixture.corners[3]}
        preview = self.api("/armcal/preview", payload)
        np.testing.assert_allclose(preview["probe"]["xy_mm"], arm[3][:2], atol=1e-4)
        saved = self.api("/armcal/save", payload)
        self.assertEqual(saved, self.api("/armcal/state"))
        self.assertEqual((saved["draft"]["raw_pixels"], saved["draft"]["arm_mm"]), (self.fixture.corners, arm))
        self.assertAlmostEqual(saved["draft"]["camera_gap_m"], .60)

    def test_legacy_auto_profile_keeps_original_measurements_and_arm_coordinates(self):
        arm, old = self.legacy_profile()
        old.pop("table_camera")
        # Bei einer Messfahrt enthält arm_mm die Messreihe, nicht die vier virtuellen Anzeigenummern.
        old.update(pixels=None, auto=True, arm_mm=arm + [[270., -25., -89.], [320., 60., -89.]])
        cal.write_record(self.path, old)
        state = self.api("/armcal/state")
        self.assertEqual(state["draft"]["reference_source"], "auto")
        probe = [315., 240.]
        expected = cv2.perspectiveTransform(np.float64([[probe]]), np.asarray(old["H"]))[0, 0]
        preview = self.api("/armcal/preview", {**state, "probe_pixel": probe})
        np.testing.assert_allclose(preview["probe"]["xy_mm"], 1000 * expected)
        self.assertEqual(self.api("/armcal/save", state), self.api("/armcal/state"))
        record, _ = cal.read_record(self.path)
        self.assertTrue(record["auto"])
        self.assertIsNone(record["pixels"])
        self.assertEqual(record["arm_mm"], old["arm_mm"])
        self.assertEqual(record["H"], old["H"])

    def test_measure_table_on_rotated_axes_and_preview_matches_saved_geometry(self):
        arm, old = self.legacy_profile()
        cal.write_record(self.path, old)
        state = self.api("/armcal/state")
        # Beide Längen ändern, ohne die vom Benutzer gemessene Ecke 1 zu verschieben.
        state["draft"].update(table_length_mm=300., table_width_mm=180.)
        origin = np.float64(arm[0][:2])
        axis_x, axis_y = np.array([-.96, .28]), np.array([.28, .96])
        second, fourth = origin + 300 * axis_x, origin + 180 * axis_y
        corners = np.array([origin, second, second + 180 * axis_y, fourth])
        preview = self.api("/armcal/preview", {**state, "probe_pixel": self.fixture.corners[1]})
        frame = preview["table_frame"]
        np.testing.assert_allclose(frame["origin_mm"], origin)
        np.testing.assert_allclose(frame["x_axis"], axis_x)
        np.testing.assert_allclose(frame["y_axis"], axis_y)
        np.testing.assert_allclose(np.array(preview["arm_corners_mm"])[:, :2], corners)
        np.testing.assert_allclose(preview["probe"]["xy_mm"], second, atol=1e-4)
        for line in preview["grid"]:
            axis = axis_x if line["axis"] == "x" else axis_y
            np.testing.assert_allclose((np.asarray(line["xy_mm"]) - origin) @ axis, line["value_mm"], atol=1e-6)
        saved = self.api("/armcal/save", state)
        self.assertEqual(saved, self.api("/armcal/state"))
        np.testing.assert_allclose(np.asarray(saved["draft"]["arm_mm"])[:, 2], np.asarray(arm)[:, 2])
        model = self.robot._table[0].table_calibration
        np.testing.assert_allclose(model.raw_to_arm(self.fixture.corners) * 1000, corners, atol=1e-4)

    def test_inconsistent_legacy_floor_heights_allow_table_preview_and_save(self):
        _, legacy = self.legacy_profile()
        self.robot.arm_dev = Mock(pos=(271., -37., 20.))
        for camera_height in (.85, .72):
            with self.subTest(camera_height=camera_height):
                legacy["table_camera"]["camera_height_m"] = camera_height
                cal.write_record(self.path, legacy)
                state = self.api("/armcal/state")
                self.assertIsNone(state["draft"]["camera_gap_m"])
                preview = self.api("/armcal/preview", {**state, "probe_pixel": [300, 240]})
                self.assertEqual(preview["arm"]["xy_mm"], [271., -37.])
                self.assertEqual(preview["arm"]["height_mm"], 133.)
                self.assertIsNone(preview["arm"]["pixel"])
                self.assertEqual(preview["probe"]["grip_projected_height_mm"], 0)
                saved = self.api("/armcal/save", state)
                self.assertEqual(saved, self.api("/armcal/state"))
                self.assertIsNone(saved["draft"]["camera_gap_m"])
                self.assertEqual(cal.read_record(self.path)[0]["H"], legacy["H"])
        self.robot.arm_dev.move.assert_not_called()

    def test_explicit_gap_above_table_controls_elevated_probe_and_can_be_cleared(self):
        state = self.api("/armcal/state")
        state["draft"].update(raw_pixels=self.fixture.corners, camera_x_m=.27, camera_y_m=-.04, camera_gap_m=.5)
        pixel = [370, 220]
        floor = self.api("/armcal/preview", {**state, "probe_pixel": pixel})["probe"]["xy_mm"]
        elevated = self.api("/armcal/preview", {**state, "probe_pixel": pixel, "probe_height_mm": 125})
        center = np.array([270., -40.])
        np.testing.assert_allclose(elevated["probe"]["xy_mm"], center + .75 * (np.asarray(floor) - center))
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/preview", {**state, "probe_pixel": pixel, "probe_height_mm": 500})
        self.assertEqual(err.exception.code, 400)
        saved = self.api("/armcal/save", state)
        self.assertEqual(saved["draft"]["camera_gap_m"], .5)
        saved["draft"]["camera_gap_m"] = None
        self.api("/armcal/save", saved)
        self.assertIsNone(self.api("/armcal/state")["draft"]["camera_gap_m"])

    def test_preview_save_reload_in_live_pipeline(self):
        with self.request("/armtest") as page:
            html = page.read()
            self.assertIn(b"cal-camera", html)
            self.assertIn(b'src="/setup3d.js"', html)
            self.assertIn(b'id="cal-map"', html)
            self.assertIn(b'id="cal-setup-3d"', html)
            self.assertIn(b'id="zone-save"', html)
            self.assertNotIn(b'id="zone-elevation"', html)
            self.assertNotIn(b"Seitenansicht", html)
            self.assertIn(b'id="cal-arm-base-position"', html)
            self.assertIn(b'Armbasis<small id="cal-arm-base-coordinates">', html)
        with self.request("/setup3d.js") as script:
            self.assertEqual(script.headers.get_content_type(), "text/javascript")
            self.assertTrue(script.read())
        with self.request("/armcal/raw.jpg") as response:
            raw = cv2.imdecode(np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(raw.shape, self.fixture.frame.shape)
        before = self.api("/armcal/state")
        draft = before["draft"]
        draft.update(raw_pixels=self.fixture.corners, curvature=0.16, mirror_x=True,
                     camera_gap_m=.55, pick_offset_mm=[5., -4.])
        body = {"draft": draft, "revision": before["revision"], "probe_pixel": [300, 240], "probe_height_mm": 35}
        preview = self.api("/armcal/preview", body)
        self.assertEqual(len(preview["outline"]), 4)
        np.testing.assert_allclose(preview["outline"][0][0], self.fixture.corners[0], atol=.01)
        self.assertGreater(len(preview["grid"]), 4)
        self.assertEqual(preview["probe"]["grip_projected_height_mm"], draft["grab_table_mm"])
        self.assertFalse(self.path.exists())
        self.robot._tools_cache = (123, {"wrench": (.22, .1)})
        after = self.api("/armcal/save", body)
        self.assertEqual(after, self.api("/armcal/state"))
        self.assertIsNone(self.robot._tools_cache)
        self.assertEqual(real_robot.PICK_OFFSET, [5, -4])
        v, grab = self.robot.table_source()
        self.assertFalse(np.array_equal(grab(), self.fixture.frame))
        xy = v.table_calibration.raw_to_arm(body["probe_pixel"], .035) * 1000
        np.testing.assert_allclose(xy, preview["probe"]["xy_mm"])
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/save", body)
        self.assertEqual(err.exception.code, 409)

    def test_invalid_optics_or_partial_legacy_offset_does_not_change_live_calibration(self):
        before = self.api("/armcal/state")
        before["draft"].update(raw_pixels=self.fixture.corners, curvature=3.)
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/save", before)
        self.assertEqual(err.exception.code, 400)
        self.assertFalse(self.path.exists())
        with self.request("/armtest/offset?dx=7&dy=8&dz=omitted") as response:
            self.assertEqual(response.status, 200)
        self.assertFalse(self.path.exists())
        self.assertEqual(real_robot.PICK_OFFSET, [0., 0.])
        self.robot.holding = "ratchet"
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/control", {"action": "loose"})
        self.assertEqual(err.exception.code, 409)

    def test_workspace_works_without_camera_and_survives_a_pending_camera_save(self):
        camera = self.api("/armcal/state")
        initial = self.api("/armcal/workspace")
        payload = json.loads(json.dumps(initial))
        payload["arm_workspace"]["zones"] = [
            {"name": "Kamerahalter", "points_mm": [[200, 150, 100], [240, 190, 160]]}]
        payload["grasp_settings"] = {"max_opening_mm": 35, "max_skew_deg": 20}
        with patch.object(self.robot, "table_raw_frame", side_effect=RuntimeError("Kamera aus")):
            saved = self.api("/armcal/workspace", payload)
            self.assertEqual(self.api("/armcal/workspace"), saved)
            self.assertEqual(self.robot.grasp_settings, payload["grasp_settings"])
            with self.assertRaises(HTTPError) as err:
                self.api("/armcal/workspace", initial)
            self.assertEqual(err.exception.code, 409)
        camera["draft"]["raw_pixels"] = self.fixture.corners
        self.api("/armcal/save", camera)
        self.assertEqual(self.api("/armcal/workspace"), saved)
        self.assertEqual(cal.read_record(self.path)[0]["arm_workspace"], saved["arm_workspace"])

    def test_motor_controls_emit_only_successful_torque_changes(self):
        robot = self.robot
        show = self.enterContext(patch.object(robot.vision_brain, "show_reaction"))
        path = "/armcal/control"
        with self.assertRaises(HTTPError) as err:
            self.api(path, {"action": "loose"})
        self.assertEqual(err.exception.code, 409)

        robot.arm_dev = Mock(teach_return_xyz=None)
        torque = robot.arm_dev.torque
        self.api("/armcal/status")
        with self.assertRaises(HTTPError) as err:
            self.api(path, {"action": "reset"})
        self.assertEqual(err.exception.code, 409)
        torque.assert_not_called()

        torque.side_effect = OSError("USB getrennt")
        with self.assertRaises(HTTPError) as err:
            self.api(path, {"action": "loose"})
        self.assertEqual(err.exception.code, 503)
        self.assertFalse(self.api("/armcal/status")["loose"])
        show.assert_not_called()

        torque.side_effect = None
        self.assertTrue(self.api(path, {"action": "loose"})["loose"])
        with self.assertRaises(HTTPError) as err:
            self.api(path, {"action": "loose"})
        self.assertEqual(err.exception.code, 409)
        show.assert_called_once_with("releasing")

        torque.side_effect = OSError("USB getrennt")
        with self.assertRaises(HTTPError) as err:
            self.api(path, {"action": "reset"})
        self.assertEqual(err.exception.code, 503)
        self.assertTrue(self.api("/armcal/status")["loose"])
        show.assert_called_once_with("releasing")

        torque.side_effect = None
        self.assertFalse(self.api(path, {"action": "reset"})["loose"])
        self.assertEqual(torque.call_args_list, [call(False), call(False), call(True), call(True)])
        self.assertEqual(show.call_args_list, [call("releasing"), call("holding")])

    def test_invalid_workspace_edits_keep_last_saved_profile(self):
        state = self.api("/armcal/workspace")
        state["arm_workspace"]["zones"] = [{"name": "Werkbank", "points_mm": [[0, 0, 0], [1, 1, 0]]}]
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/workspace", state)
        self.assertEqual(err.exception.code, 400)
        state["arm_workspace"]["zones"] = []
        state["grasp_settings"]["max_skew_deg"] = -1
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/workspace", state)
        self.assertEqual(err.exception.code, 400)
        self.assertFalse(self.path.exists())

    def test_workspace_accepts_all_advertised_zones_and_teach_points(self):
        state = self.api("/armcal/workspace")
        points = [[i / 10, i / 20, i / 30] for i in range(256)]
        state["arm_workspace"]["zones"] = [
            {"name": f"Zone {i}", "points_mm": points} for i in range(32)]
        saved = self.api("/armcal/workspace", state)
        self.assertEqual(self.api("/armcal/workspace"), saved)
        self.assertEqual(saved["arm_workspace"]["zones"], state["arm_workspace"]["zones"])

    def test_grasp_limits_apply_at_the_measured_grasp_point(self):
        v = self.robot._table[0]
        v.H = np.diag([.001, .001, 1.])
        self.robot.table_dets = [{"name": "pliers", "center": (250, 0), "angle": 0.1, "conf": 1,
                                 "poly": [[220, -20], [280, -20], [280, 20], [220, 20]]}]
        self.robot.grasp_settings = {"max_opening_mm": 45, "max_skew_deg": 15}
        self.assertIsNone(self.robot.grasp_problem("pliers"))
        self.robot.grasp_settings["max_opening_mm"] = 39
        self.assertEqual(self.robot.grasp_problem("pliers"), "wide")
        self.robot.grasp_settings["max_skew_deg"] = 5
        self.assertEqual(self.robot.grasp_problem("pliers"), "skew")

    def test_static_grips_and_hand_guidance_accept_profiles_without_moving(self):
        r = self.robot
        r.arm_dev = Mock(pos=None)
        r.vision_brain = Brain(r)
        for arm, holding, manual, loose in (("home", None, True, False), ("holding", "pliers", False, False),
                                            ("handover", "pliers", False, False), ("blocked", None, True, False),
                                            ("home", None, False, True)):
            with self.subTest(arm=arm, loose=loose):
                r.arm, r.holding, r.manual_grip = arm, holding, manual
                real_robot.ARMCAL["loose"] = loose
                if holding:
                    r.vision_brain.state = "HANDOVER"
                    r.vision_brain.stop()
                    r.vision_brain.tick(.05)
                    self.assertEqual(r.vision_brain.state, "IDLE")
                blocked = self.api("/armcal/status")["blocked"]
                self.assertIsNone(blocked["save"])
                self.assertIsNone(blocked["position"])
                self.assertTrue(blocked["grip"])
                self.assertTrue(blocked["loose"])
                state = self.api("/armcal/state")
                state["draft"].update(raw_pixels=self.fixture.corners)
                state["draft"]["pick_offset_mm"][0] += 1
                self.api("/armcal/save", state)
                workspace = self.api("/armcal/workspace")
                workspace["grasp_settings"]["max_skew_deg"] += 1
                self.api("/armcal/workspace", workspace)
                self.assertEqual((r.arm, r.holding, r.manual_grip, real_robot.ARMCAL["loose"]),
                                 (arm, holding, manual, loose))
        r.arm_dev.torque.assert_not_called()
        r.arm_dev.grip.assert_not_called()
        r.arm_dev.move.assert_not_called()

    def test_camera_offline_uses_only_previously_saved_resolution(self):
        state = self.api("/armcal/state")
        state["draft"]["raw_pixels"] = self.fixture.corners
        with patch.object(self.robot, "table_raw_frame", side_effect=RuntimeError("Kamera aus")):
            for path, body in (("/armcal/state", None), ("/armcal/save", state), ("/armcal/preview", state)):
                with self.assertRaises(HTTPError) as err:
                    self.api(path, body)
                self.assertEqual(err.exception.code, 503)
        self.api("/armcal/save", state)
        self.robot.vision_mode = "off"
        with patch.object(self.robot, "table_raw_frame", side_effect=OSError("Kamera aus")):
            draft = self.api("/armcal/state")
            draft["draft"]["pick_offset_mm"][0] += 4
            self.assertTrue(self.api("/armcal/preview", draft)["outline"])
            self.assertEqual(self.api("/armcal/save", draft)["draft"]["image_size"], [640, 480])
            self.assertEqual(self.api("/armcal/state")["draft"]["pick_offset_mm"], [4, 0])

    def test_recognition_pause_allows_static_grip_and_hand_guidance(self):
        r = self.robot
        r.vision_brain = Brain(r)
        r.arm_dev = Mock()
        r.arm, r.holding = "handover", "pliers"
        r.vision_brain.state = "HANDOVER"
        with self.assertRaisesRegex(RuntimeError, "HANDOVER"):
            r.set_vision_mode("off")
        r.vision_brain.stop()
        r.vision_brain.tick(.05)
        r.set_vision_mode("off")
        self.assertEqual((r.vision_mode, r.arm, r.holding), ("off", "handover", "pliers"))
        r.set_vision_mode("on")
        r.arm, r.holding = "home", None
        real_robot.ARMCAL["loose"] = True
        r.set_vision_mode("off")
        self.assertTrue(real_robot.ARMCAL["loose"])
        r.set_vision_mode("on")
        real_robot.ARMTEST["running"] = True
        with self.assertRaisesRegex(RuntimeError, "Greiftest"):
            r.set_vision_mode("off")
        r.arm_dev.torque.assert_not_called()
        r.arm_dev.grip.assert_not_called()

    def test_profile_save_waits_for_read_only_poll(self):
        r = self.robot
        r.holding, r.arm = "pliers", "holding"
        workspace = self.api("/armcal/workspace")
        poll_busy, release_poll, save_started = threading.Event(), threading.Event(), threading.Event()

        def feedback():
            poll_busy.set()
            release_poll.wait(3)
            return {"t": 2.85}

        r.arm_dev = Mock(feedback=feedback)
        def save_profile():
            save_started.set()
            return real_robot.workspace_api(r, workspace)

        with ThreadPoolExecutor(max_workers=2) as pool:
            read = pool.submit(r._poll_grip)
            self.assertTrue(poll_busy.wait(1))
            save = pool.submit(save_profile)
            try:
                self.assertTrue(save_started.wait(1))
                with self.assertRaises(TimeoutError):
                    save.result(timeout=.05)
            finally:
                release_poll.set()
            read.result(timeout=3)
            self.assertEqual(save.result(timeout=3), workspace)
        self.assertEqual(r.holding, "pliers")

    def test_waiting_recipient_shows_reason_and_locks_grip_camera_and_calibration(self):
        r = self.robot
        brain = r.vision_brain
        brain.goal = "bring"
        brain._to("WAIT_RECIPIENT")
        r.arm_dev = Mock()
        r.front_calibrating = False
        self.assertIn("dieselbe Person", self.api("/status")["text"])
        controls = real_robot.operator_controls(r, brain, commands_available=True)
        self.assertEqual(controls["grip_action"], "release")
        self.assertFalse(controls["grip_available"])
        self.assertIn("dieselbe Person", controls["grip_reason"])
        blocks = self.api("/armcal/status")["blocked"]
        self.assertTrue(blocks["save"])
        self.assertTrue(blocks["move_point"])
        self.assertIsNone(blocks["position"])
        with self.assertRaises(HTTPError) as err:
            self.api("/armcal/workspace", self.api("/armcal/workspace"))
        self.assertEqual(err.exception.code, 409)
        with self.assertRaisesRegex(RuntimeError, "WAIT_RECIPIENT"):
            r.set_vision_mode("off")
        self.assertEqual(r.vision_mode, "auto")
        with patch.dict(real_robot.CAL_STATUS, text=""), patch.object(real_robot, "fit_front") as fit:
            real_robot.calibrate(r, seconds=0)
            self.assertIn("Übergabe", real_robot.CAL_STATUS["text"])
            self.assertFalse(r.front_calibrating)
            fit.assert_not_called()

    def test_save_during_real_job_stays_blocked_after_stop_until_motion_finishes(self):
        r = self.robot
        r.arm_dev = Mock(pos=None)
        r.vision_brain = Brain(r)
        camera, workspace = self.api("/armcal/state"), self.api("/armcal/workspace")
        camera["draft"]["raw_pixels"] = self.fixture.corners
        running, finish, workers = threading.Event(), threading.Event(), []

        def move(device):
            workers.append(threading.current_thread())
            running.set()
            finish.wait(5)

        r._arm_job(move, 0)
        self.assertTrue(running.wait(1))
        try:
            r.vision_brain.stop()
            r.vision_brain.tick(.05)
            for path, payload in (("/armcal/save", camera), ("/armcal/workspace", workspace),
                                  ("/armcal/control", {"action": "loose"})):
                with self.assertRaises(HTTPError) as err:
                    self.api(path, payload)
                self.assertEqual(err.exception.code, 409)
                self.assertIn("Armbewegung", json.load(err.exception)["error"])
            self.assertFalse(self.path.exists())
        finally:
            finish.set()
        workers[0].join(timeout=3)
        self.assertIsNone(self.api("/armcal/status")["blocked"]["save"])
        self.api("/armcal/save", camera)

    def test_motor_release_rechecks_base_and_job_and_excludes_drive_until_refixed(self):
        r = self.robot
        r.base, r.arm_dev, r.vision_brain = Mock(), Mock(teach_return_xyz=None), Brain(r)
        for state, v, pending in (("DRIVE", 0, False), ("IDLE", .2, False), ("IDLE", 0, True)):
            r.vision_brain.state, r.v, r.vision_brain.grip_pending = state, v, pending
            with self.assertRaises(HTTPError) as err:
                self.api("/armcal/control", {"action": "loose"})
            self.assertEqual(err.exception.code, 409)
        r.arm_dev.torque.assert_not_called()
        r.vision_brain.grip_pending = False
        entering_torque, proceed = threading.Event(), threading.Event()

        def torque(on):
            if not on:
                entering_torque.set()
                proceed.wait(3)

        r.arm_dev.torque.side_effect = torque
        with ThreadPoolExecutor(max_workers=1) as pool:
            pending = pool.submit(self.api, "/armcal/control", {"action": "loose"})
            self.assertTrue(entering_torque.wait(1))
            r.drive(.1, 0)
            self.assertEqual(r.v, 0)
            proceed.set()
            self.assertTrue(pending.result(timeout=3)["loose"])
        r.drive(.1, 0)
        self.assertEqual(r.v, 0)
        self.assertFalse(self.api("/armcal/control", {"action": "reset"})["loose"])
        r.drive(.1, 0)
        self.assertGreater(r.v, 0)

    def test_failed_movement_blocks_queued_release_before_arm_lock_is_handed_over(self):
        r = self.robot
        r.arm_dev = Mock()
        r.arm, r.holding = "holding", "pliers"
        handling_error, finish = threading.Event(), threading.Event()
        original_failure = r._arm_failed
        def delayed_failure(exc):
            handling_error.set()
            finish.wait(3)
            original_failure(exc)

        make_thread, workers = threading.Thread, []
        def record_worker(**kwargs):
            worker = make_thread(**kwargs)
            workers.append(worker)
            return worker

        with patch.object(r, "_arm_failed", delayed_failure), patch("real_robot.threading.Thread", side_effect=record_worker):
            try:
                r._arm_job(Mock(side_effect=RuntimeError("Fahrt nicht bestätigt")), 0)
                self.assertTrue(handling_error.wait(1))
                r.arm_release()
                self.assertTrue(r._arm_lock.locked())
                self.assertEqual(r.holding, "pliers")
            finally:
                finish.set()
                for worker in workers:
                    worker.join(timeout=3)
        r.arm_dev.release.assert_not_called()
        self.assertEqual(r.arm, "blocked")
        self.assertTrue(r.manual_grip)
        self.assertFalse(r.busy())

    def test_changing_grasp_limits_revokes_an_existing_camera_pick(self):
        state = self.api("/armcal/workspace")
        self.robot.grasp_settings = state["grasp_settings"]
        v = self.robot._table[0]
        v.H = np.diag([.001, .001, 1.])
        det = {"name": "pliers", "center": (250, 0), "angle": 0., "conf": 1.,
               "poly": np.float32([[200, -15], [300, -15], [300, 15], [200, 15]])}
        with patch.object(v, "detect", return_value=[det]):
            pose = self.robot.tool_poses()["pliers"]
            self.assertIsNone(self.robot.grasp_problem("pliers"))
            state["grasp_settings"]["max_opening_mm"] = 20
            self.api("/armcal/workspace", state)
            self.assertFalse(self.robot.arm_pick("pliers", *pose.grasp_xy))
            self.robot.tool_poses()
            self.assertEqual(self.robot.grasp_problem("pliers"), "wide")


if __name__ == "__main__":
    unittest.main()
