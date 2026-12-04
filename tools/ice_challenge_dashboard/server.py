"""Local dashboard server and a small ingest API for recognition results."""

import argparse
import json
from datetime import datetime, timezone
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock

from mission_ros import MissionROS


DIST = Path(__file__).resolve().parent / "dist"
MAX_BODY = 2 * 1024 * 1024
lock = Lock()
mission = None
latest = {"updatedAt": None, "armatures": []}


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(DIST), **kwargs)

    def send_json(self, status, data):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/mission":
            self.send_json(200, mission.snapshot())
            return
        parts = self.path.split('?', 1)[0].strip('/').split('/')
        if len(parts) in (3, 4) and parts[:2] in (['api', 'frame'], ['api', 'crop']):
            try:
                slot = int(parts[2])
            except ValueError:
                slot = 0
            kind = parts[3] if len(parts) == 4 else None
            image = mission.image(slot, kind) if slot in (1, 2, 3, 4) else None
            if image is None:
                self.send_error(404, 'Кадр ещё не получен')
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(image)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(image)
            return
        if self.path.split("?", 1)[0] == "/api/results":
            with lock:
                data = dict(latest)
                slots = {item["slot"]: dict(item) for item in latest["armatures"]}
            for item in mission.vision_snapshot():
                slots[item['slot']] = item
            status = mission.snapshot()["mission"] or {}
            for key, marker in status.get("aruco", {}).items():
                slot = int(key)
                slots.setdefault(slot, {"slot": slot})["arucoId"] = marker
            data["armatures"] = list(slots.values())
            self.send_json(200, data)
            return
        super().do_GET()

    def do_POST(self):
        if self.path in ("/api/mission/start", "/api/mission/estop"):
            if self.headers.get("X-Ice-Command") != "1":
                self.send_json(403, {"message": "Команда принимается со страницы дашборда"})
                return
            status, message = mission.command(self.path.rsplit("/", 1)[-1])
            self.send_json(status, {"message": message})
            return
        if self.path != "/api/results":
            self.send_json(404, {"error": "Not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                self.send_json(413, {"error": "JSON body must be between 1 byte and 2 MB"})
                return
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict) or not isinstance(data.get("armatures"), list):
                raise ValueError("Expected an object with an armatures array")
            slots = [item.get("slot") for item in data["armatures"] if isinstance(item, dict)]
            if len(slots) != len(data["armatures"]) or any(type(slot) is not int or slot not in (1, 2, 3, 4) for slot in slots) or len(set(slots)) != len(slots):
                raise ValueError("Slots must be unique integers from 1 to 4")
        except (ValueError, json.JSONDecodeError) as error:
            self.send_json(400, {"error": str(error)})
            return
        if mission.node is not None:
            mission.results.publish(mission.string(data=json.dumps(data)))
        data["updatedAt"] = datetime.now(timezone.utc).isoformat()
        with lock:
            latest.clear()
            latest.update(data)
        self.send_json(200, {"ok": True, "updatedAt": data["updatedAt"]})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Serve the Ice Challenge dashboard")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    mission = MissionROS()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"Dashboard: http://127.0.0.1:{args.port}/", flush=True)
    server.serve_forever()
