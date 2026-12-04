"""验收工具测试：无需浏览器、摄像头或底盘。"""
from pathlib import Path
import json
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import cv2
from test_vision import lane
from test_ground_path import plane_scene
from vision_acceptance import AcceptanceViewer, create_app


class AcceptanceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.image = self.root/"input.png"
        self.assertTrue(cv2.imwrite(str(self.image), lane()))
        self.viewer = AcceptanceViewer(str(self.image), {"vision": {}}, live=False,
                                       output_dir=self.root/"evidence")
        self.viewer.start()
        with self.viewer.condition:
            self.assertTrue(self.viewer.condition.wait_for(lambda: self.viewer.latest is not None, timeout=3))
        self.client = create_app(self.viewer).test_client()

    def tearDown(self):
        self.viewer.close()
        self.temp.cleanup()

    def test_background_processes_without_browser(self):
        status = self.viewer.status()
        self.assertEqual(status["total"], 1)
        self.assertIsNone(status["fps"])
        self.assertTrue(status["latest"]["result"]["valid"])
        self.assertEqual(status["source_kind"], "image")

    def test_page_status_and_stream(self):
        page = self.client.get("/")
        self.assertIn("二值图", page.get_data(as_text=True))
        self.assertEqual(self.client.get("/status").status_code, 200)
        self.assertEqual(self.client.get("/stream/unknown").status_code, 404)
        stream = self.client.get("/stream/overlay", buffered=False)
        self.assertIn(b"Content-Type: image/jpeg", next(iter(stream.response)))
        stream.close()

    def test_snapshot_is_same_frame_with_configuration(self):
        response = self.client.post("/snapshot")
        self.assertEqual(response.status_code, 200)
        folder = Path(response.get_json()["path"])
        self.assertEqual({p.name for p in folder.iterdir()},
                         {"raw.jpg", "overlay.jpg", "mask.jpg", "status.json", "config.yaml"})
        data = json.loads((folder/"status.json").read_text())
        self.assertEqual(data["latest"]["frame"], 1)
        for name in ("raw.jpg", "overlay.jpg", "mask.jpg"):
            self.assertEqual(cv2.imread(str(folder/name)).shape[:2], (480, 640))

    def test_reset_clears_counters_and_reprocesses_static_image(self):
        sequence = self.viewer.sequence
        self.assertEqual(self.client.post("/reset").status_code, 200)
        with self.viewer.condition:
            self.assertTrue(self.viewer.condition.wait_for(lambda: self.viewer.sequence > sequence, timeout=3))
        self.assertEqual(self.viewer.status()["total"], 1)

    def test_stale_or_finished_input_cannot_be_effectively_valid(self):
        with self.viewer.condition:
            self.viewer.static = False
            self.viewer.latest["captured_at"] -= 2
        status = self.viewer.status()
        self.assertTrue(status["stale"])
        self.assertFalse(status["effective_valid"])
        with self.viewer.condition:
            self.viewer.finished = True
        self.assertFalse(self.viewer.status()["effective_valid"])

    def test_ground_stream_snapshot_and_stale_reference(self):
        self.viewer.close()
        frame = cv2.cvtColor(255-plane_scene("right_corner"), cv2.COLOR_GRAY2BGR)
        self.assertTrue(cv2.imwrite(str(self.image), frame))
        self.viewer = AcceptanceViewer(str(self.image), {"vision": {}, "ground": {"enabled": True, "single_side_offset_mm": 75}},
                                       live=False, output_dir=self.root/"ground-evidence")
        self.viewer.start()
        with self.viewer.condition:
            self.assertTrue(self.viewer.condition.wait_for(lambda: self.viewer.latest is not None, timeout=3))
        client = create_app(self.viewer).test_client()
        status = client.get('/status').get_json()
        self.assertTrue(status['latest']['result']['ground_enabled'])
        self.assertTrue(status['effective_reference_valid'])
        self.assertGreater(len(status['latest']['result']['ground_path_mm']), 10)
        stream = client.get('/stream/ground', buffered=False)
        self.assertIn(b'Content-Type: image/jpeg', next(iter(stream.response)))
        stream.close()
        folder = Path(client.post('/snapshot').get_json()['path'])
        self.assertTrue((folder/'ground.jpg').is_file())
        with self.viewer.condition:
            self.viewer.static = False
            self.viewer.latest['captured_at'] -= 2
        self.assertFalse(self.viewer.status()['effective_reference_valid'])
