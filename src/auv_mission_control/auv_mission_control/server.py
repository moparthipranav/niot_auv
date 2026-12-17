"""Mission control web server. Run it on the mission Jetson, open http://<jetson-ip>:8080 on the laptop.

Only the standard library is used, and the page loads nothing from the internet, so it
works at a pool with no internet connection.
"""
import argparse
import json
import mimetypes
import os
import re
import signal
import socket
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import yaml

from . import config_tools
from .controller import ControllerError, MissionController

WEB_DIR = Path(__file__).resolve().parent / "web"
MAX_BODY = 4 * 1024 * 1024
CHUNK = 256 * 1024
RUN_FILE_TYPES = {".json": "application/json", ".mp4": "video/mp4", ".webm": "video/webm",
                  ".avi": "video/x-msvideo"}


def default_data_dir() -> Path:
    if os.environ.get("AUV_MISSION_DATA"):
        return Path(os.environ["AUV_MISSION_DATA"])
    if Path("/ws/mission_data").is_dir():
        return Path("/ws/mission_data")
    return Path.home() / "auv_mission_data"


def make_handler(controller: MissionController):
    class Handler(BaseHTTPRequestHandler):
        server_version = "AUVMissionControl/1.0"

        def log_message(self, fmt, *args):  # keep the console for real problems
            pass

        # ---- helpers ----
        def _send(self, status: int, body: bytes, content_type: str, extra=None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for key, value in (extra or {}).items():
                self.send_header(key, value)
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(body)

        def _send_file(self, path: Path, content_type: str, download_name: str, inline: bool) -> None:
            """Stream a file; answer Range requests so the browser can seek in a video."""
            size = path.stat().st_size
            start, end = 0, size - 1
            status = 200
            match = re.fullmatch(r"bytes=(\d*)-(\d*)", (self.headers.get("Range") or "").strip())
            if match and size > 0 and (match.group(1) or match.group(2)):
                if match.group(1):
                    start = int(match.group(1))
                    end = min(int(match.group(2)), size - 1) if match.group(2) else size - 1
                else:  # the last N bytes
                    start = max(0, size - int(match.group(2)))
                if start > end or start >= size:
                    self.send_response(416)
                    self.send_header("Content-Range", f"bytes */{size}")
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                status = 206
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(end - start + 1 if size else 0))
            self.send_header("Accept-Ranges", "bytes")
            self.send_header("Cache-Control", "no-store")
            if status == 206:
                self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
            if not inline:
                self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
            self.end_headers()
            if self.command == "HEAD" or size == 0:
                return
            with open(path, "rb") as f:
                f.seek(start)
                remaining = end - start + 1
                while remaining > 0:
                    chunk = f.read(min(CHUNK, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)

        def _json(self, data, status: int = 200) -> None:
            self._send(status, json.dumps(data).encode("utf-8"), "application/json")

        def _error(self, status: int, message: str, details=None) -> None:
            self._json({"error": message, "details": details or {}}, status)

        def _body(self) -> dict:
            length = int(self.headers.get("Content-Length") or 0)
            if length > MAX_BODY:
                raise ControllerError("Request too large", status=413)
            if length == 0:
                return {}
            try:
                data = json.loads(self.rfile.read(length).decode("utf-8"))
            except ValueError:
                raise ControllerError("Body is not valid JSON")
            if not isinstance(data, dict):
                raise ControllerError("Body must be a JSON object")
            return data

        def _dispatch(self, method: str) -> None:
            url = urlparse(self.path)
            parts = [p for p in url.path.split("/") if p]
            query = parse_qs(url.query)
            try:
                if not parts or parts[0] != "api":
                    if method in ("GET", "HEAD"):
                        return self._static(url.path)
                    return self._error(404, "Not found")
                self._api(method, parts[1:], query)
            except ControllerError as exc:
                self._error(exc.status, str(exc), exc.details)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:  # report, never kill the server
                controller.node.get_logger().error(f"{method} {self.path}: {exc!r}")
                try:
                    self._error(500, f"{type(exc).__name__}: {exc}")
                except OSError:
                    pass

        def do_GET(self):
            self._dispatch("GET")

        def do_HEAD(self):
            self._dispatch("HEAD")

        def do_POST(self):
            self._dispatch("POST")

        def do_PUT(self):
            self._dispatch("PUT")

        def do_DELETE(self):
            self._dispatch("DELETE")

        def _static(self, path: str) -> None:
            name = "index.html" if path in ("", "/") else path.lstrip("/")
            target = (WEB_DIR / name).resolve()
            if WEB_DIR not in target.parents or not target.is_file():
                return self._error(404, "Not found")
            content_type = mimetypes.guess_type(str(target))[0] or "application/octet-stream"
            if content_type.startswith("text/") or content_type.endswith("javascript"):
                content_type += "; charset=utf-8"
            self._send(200, target.read_bytes(), content_type)

        # ---- API ----
        def _api(self, method: str, parts, query) -> None:
            route = (method, *parts[:1])
            rest = parts[1:]
            if route == ("GET", "state"):
                return self._json(controller.state())
            if route == ("GET", "track"):
                since = float(query.get("since", ["0"])[0] or 0)
                return self._json({"points": controller.track(since)})
            if route == ("GET", "defaults"):
                return self._json(controller.defaults())
            if route == ("POST", "validate"):
                return self._json(controller.check_config(self._body()))
            if route == ("POST", "hardware"):
                return self._json({"checks": controller.hardware_checks(self._body())})
            if route == ("POST", "yaml") and rest == ["parse"]:
                try:
                    return self._json({"data": yaml.safe_load(self._body().get("text", "")) or {}})
                except yaml.YAMLError as exc:
                    raise ControllerError(f"YAML error: {exc}")
            if route == ("POST", "yaml") and rest == ["dump"]:
                return self._json({"text": yaml.safe_dump(self._body().get("data", {}), sort_keys=False)})
            if parts[:1] == ["profiles"]:
                return self._profiles(method, rest)
            if route == ("POST", "launch"):
                return self._json(controller.launch(self._body()))
            if route == ("POST", "start"):
                body = self._body()
                return self._json(controller.start(float(body.get("delay_sec", 0)),
                                                   zero_position=bool(body.get("zero_position", True))))
            if route == ("POST", "zero_position"):
                controller.zero_position()
                return self._json({"ok": True})
            if route == ("POST", "cancel_start"):
                controller.cancel_start()
                return self._json({"ok": True})
            if route == ("POST", "abort"):
                controller.abort()
                return self._json({"ok": True})
            if route == ("POST", "stop"):
                controller.stop()
                return self._json({"ok": True})
            if route == ("GET", "camera") and len(rest) == 1:
                frame = controller.node.want_camera(rest[0].replace(".jpg", ""))
                if frame is None:
                    return self._error(404, "No frame yet: the camera node may not be running")
                return self._send(200, frame[0], "image/jpeg",
                                  {"X-Frame-Age": f"{time.time() - frame[1]:.1f}"})
            if parts[:1] == ["runs"]:
                return self._runs(method, rest, query)
            self._error(404, "Unknown API call")

        def _profiles(self, method: str, rest) -> None:
            if method == "GET" and not rest:
                return self._json({"profiles": controller.list_profiles()})
            if len(rest) != 1:
                return self._error(404, "Unknown profile call")
            if method == "GET":
                return self._json(controller.get_profile(rest[0]))
            if method == "PUT":
                return self._json(controller.save_profile(rest[0], self._body()))
            if method == "DELETE":
                controller.delete_profile(rest[0])
                return self._json({"ok": True})
            self._error(405, "Method not allowed")

        def _runs(self, method: str, rest, query=None) -> None:
            if method == "GET" and not rest:
                return self._json({"runs": controller.list_runs()})
            if not rest:
                return self._error(405, "Method not allowed")
            run_id = rest[0]
            if method == "GET" and len(rest) == 1:
                return self._json(controller.get_run(run_id))
            if method == "DELETE" and len(rest) == 1:
                controller.delete_run(run_id)
                return self._json({"ok": True})
            if method == "GET" and rest[1:] == ["config"]:
                return self._json(controller.run_config(run_id))
            if method == "PUT" and rest[1:] == ["notes"]:
                controller.update_notes(run_id, str(self._body().get("notes", "")))
                return self._json({"ok": True})
            if method == "GET" and len(rest) == 3 and rest[1] == "files":
                path = controller.run_file(run_id, rest[2])
                content_type = RUN_FILE_TYPES.get(path.suffix, "text/plain; charset=utf-8")
                inline = (query or {}).get("inline", ["0"])[0] == "1"
                return self._send_file(path, content_type, f"{run_id}_{path.name}", inline)
            self._error(404, "Unknown run call")

    return Handler


def local_addresses():
    addresses = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            addresses.add(info[4][0])
    except OSError:
        pass
    for probe in ("192.168.20.2", "8.8.8.8"):  # no packet is sent: this only picks the route
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect((probe, 9))
                addresses.add(s.getsockname()[0])
        except OSError:
            pass
    return sorted(a for a in addresses if not a.startswith("127."))


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description="AUV mission control web UI")
    parser.add_argument("--host", default="0.0.0.0", help="address to listen on")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--data-dir", type=Path, default=default_data_dir(),
                        help="where runs and profiles are kept")
    args, ros_args = parser.parse_known_args(argv)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    from .ros_link import MissionControlNode

    # Our own Ctrl-C/SIGTERM handling: rclpy's handler would leave the HTTP server running
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionControlNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    controller = MissionController(node, args.data_dir, lambda: config_tools.load_defaults())
    server = ThreadingHTTPServer((args.host, args.port), make_handler(controller))
    server.daemon_threads = True

    def request_shutdown(signum, frame):
        # shutdown() waits for serve_forever, which runs in this thread: call it from another
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    print(f"Mission control running. Data in {args.data_dir}", flush=True)
    for address in local_addresses() or ["<jetson-ip>"]:
        print(f"  open http://{address}:{args.port} on the laptop", flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        print("Mission control stopping: stopping the nodes it launched", flush=True)
        controller.stop()
        deadline = time.monotonic() + sum((20.0, 5.0, 5.0))
        while controller.running() and time.monotonic() < deadline:
            time.sleep(0.2)
        server.server_close()
        node.recorder.close()
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
