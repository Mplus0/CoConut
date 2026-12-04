"""Browser acceptance for both recorded algorithms, with exact-frame inspection."""

import argparse
import functools
import json
from pathlib import Path
import threading
from uuid import uuid4
import cv2
from flask import Flask, Response, abort, jsonify, request, send_file, render_template

from .replay import input_video


class Frames:
    def __init__(self):
        self.captures = {}
        self.lock = threading.Lock()

    @functools.lru_cache(maxsize=24)
    def jpeg(self, path, index):
        with self.lock:
            if path not in self.captures:
                self.captures[path] = cv2.VideoCapture(path)
            capture = self.captures[path]
            capture.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, image = capture.read()
            if not ok:
                return None
            ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
            return data.tobytes() if ok else None


def create_app(results, default_algorithm="both", review_file=None):
    results = Path(results).resolve()
    report = json.loads((results / "report.json").read_text())
    rows = {
        key: [json.loads(line) for line in (results / file).read_text().splitlines()]
        for key, file in (("eight", "frames.jsonl"), ("current", "baseline.jsonl"))
    }
    source = Path(report["source"])
    if not source.is_file():
        source = input_video()
    frames = Frames()
    n = min(len(r) for r in rows.values())
    fps = report.get("fps", 30.0)
    assets = {
        ("eight", "trajectory"): "trajectory",
        ("eight", "boundaries"): "boundaries",
        ("eight", "corners"): "corners",
        ("eight", "birdseye"): "birdseye",
        ("current", "trajectory"): "baseline",
        ("current", "mask"): "baseline-mask",
        ("current", "birdseye"): "baseline-birdseye",
        ("both", "comparison"): "comparison",
    }
    app = Flask(__name__)
    app.config["REVIEW_FILE"] = (
        Path(review_file) if review_file else results / "manual-review.jsonl"
    )
    write_lock = threading.Lock()

    @app.get("/")
    def root():
        return render_template("acceptance.html", algorithm=default_algorithm, frames=n, fps=fps)

    @app.get("/<algorithm>")
    def page(algorithm):
        if algorithm not in ("eight", "current", "both"):
            abort(404)
        return render_template("acceptance.html", algorithm=algorithm, frames=n, fps=fps)

    @app.get("/api/report")
    def metrics():
        return jsonify(report)

    @app.get("/api/record/<algorithm>/<int:index>")
    def record(algorithm, index):
        if algorithm not in rows or not 0 <= index < n:
            abort(404)
        return jsonify(rows[algorithm][index])

    @app.get("/api/frame/<algorithm>/<kind>/<int:index>.jpg")
    def image(algorithm, kind, index):
        if not 0 <= index < n:
            abort(404)
        if algorithm == "raw" and kind == "raw":
            path = source
        else:
            stem = assets.get((algorithm, kind))
            if not stem:
                abort(404)
            path = results / (stem + ".avi")
        data = frames.jpeg(str(path), index)
        if data is None:
            abort(404)
        return Response(
            data, mimetype="image/jpeg", headers={"Cache-Control": "private, max-age=3600"}
        )

    @app.get("/media/<algorithm>/<kind>")
    def video(algorithm, kind):
        stem = assets.get((algorithm, kind))
        if not stem:
            abort(404)
        path = results / (stem + ".mp4")
        if not path.exists():
            abort(404, description="MP4 missing: run benchmark with --mp4")
        return send_file(path, mimetype="video/mp4", conditional=True)

    @app.get("/download/<name>")
    def download(name):
        if name not in (
            "frames.jsonl",
            "frames.csv",
            "baseline.jsonl",
            "report.json",
            "audit.json",
            "threshold-sweep.json",
            "manual-review.jsonl",
        ):
            abort(404)
        path = results / name
        if not path.exists():
            abort(404)
        return send_file(path, as_attachment=True)

    @app.route("/api/reviews", methods=["GET", "POST"])
    def reviews():
        path = app.config["REVIEW_FILE"]
        if request.method == "GET":
            return jsonify(
                [json.loads(x) for x in path.read_text().splitlines()] if path.exists() else []
            )
        data = request.get_json(silent=True) or {}
        if (
            data.get("algorithm") not in rows
            or type(data.get("frame")) is not int
            or not 0 <= data["frame"] < n
            or data.get("verdict") not in ("pass", "fail", "uncertain")
            or not isinstance(data.get("note", ""), str)
        ):
            return jsonify(error="请选择算法、有效帧号和验收结果"), 400
        entry = dict(
            id=uuid4().hex,
            algorithm=data["algorithm"],
            frame=data["frame"],
            time_s=data["frame"] / fps,
            verdict=data["verdict"],
            note=data.get("note", "")[:4000],
        )
        with write_lock:
            with path.open("a") as output:
                output.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return jsonify(entry), 201

    return app


def main(default_algorithm="both"):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--results", type=Path, default=Path(__file__).with_name("results") / "final"
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument(
        "--port", type=int, default=5011 if default_algorithm == "current" else 5010
    )
    parser.add_argument(
        "--algorithm", choices=("eight", "current", "both"), default=default_algorithm
    )
    args = parser.parse_args()
    app = create_app(args.results, args.algorithm)
    print(f"Browser acceptance: http://127.0.0.1:{args.port}/{args.algorithm}", flush=True)
    app.run(host=args.host, port=args.port, threaded=True, debug=False, use_reloader=False)


if __name__ == "__main__":
    main()
