"""Browser contracts use small temporary results, never overwrite human reviews."""

import json
from pathlib import Path
import tempfile
import unittest
import cv2
import numpy as np
from vision_8neighbor.acceptance import create_app


class BrowserTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1] / "results")
        self.root = Path(self.temp.name)
        row = dict(
            frame=0,
            reference_path_valid=False,
            mode="lost",
            near_valid=False,
            far_valid=False,
            reference_path=[],
        )
        for name in ("frames.jsonl", "baseline.jsonl"):
            (self.root / name).write_text(json.dumps(row) + "\n")
        writer = cv2.VideoWriter(
            str(self.root / "source.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 30, (64, 48)
        )
        writer.write(np.full((48, 64, 3), 180, np.uint8))
        writer.release()
        report = dict(source=str(self.root / "source.avi"), frames=1, fps=30, eight={}, baseline={})
        (self.root / "report.json").write_text(json.dumps(report))
        self.app = create_app(self.root)
        self.client = self.app.test_client()

    def tearDown(self):
        self.temp.cleanup()

    def test_both_algorithm_pages_and_records(self):
        for algorithm in ("eight", "current", "both"):
            response = self.client.get("/" + algorithm)
            self.assertEqual(response.status_code, 200)
            self.assertIn("position", response.text)
        for algorithm in ("eight", "current"):
            self.assertEqual(
                self.client.get("/api/record/" + algorithm + "/0").json["mode"], "lost"
            )
            self.assertEqual(self.client.get("/api/record/" + algorithm + "/1").status_code, 404)

    def test_exact_raw_frame_and_media_allowlist(self):
        response = self.client.get("/api/frame/raw/raw/0.jpg")
        self.assertEqual(response.status_code, 200)
        self.assertTrue(response.data.startswith(b"\xff\xd8"))
        self.assertEqual(self.client.get("/api/frame/raw/raw/1.jpg").status_code, 404)
        self.assertEqual(self.client.get("/download/config.yaml").status_code, 404)

    def test_review_append_and_validation(self):
        self.assertEqual(self.client.get("/api/reviews").json, [])
        data = dict(
            algorithm="eight",
            frame=0,
            verdict="uncertain",
            note="boundary visible; reference absent",
        )
        response = self.client.post("/api/reviews", json=data)
        self.assertEqual(response.status_code, 201)
        self.assertEqual(self.client.get("/api/reviews").json[0]["note"], data["note"])
        data["frame"] = 5
        self.assertEqual(self.client.post("/api/reviews", json=data).status_code, 400)


if __name__ == "__main__":
    unittest.main()
