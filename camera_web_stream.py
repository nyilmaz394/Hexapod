#!/usr/bin/env python3
"""Serve the Raspberry Pi camera as an MJPEG stream on the local network."""

import argparse
import io
import json
import socket
import socketserver
import sys
import threading
import time
from http import server
from urllib.parse import urlsplit


INDEX_PAGE = b"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Hexapod Camera</title>
  <style>
    html, body { height: 100%; margin: 0; background: #101214; color: #f4f5f6; }
    body { display: grid; grid-template-rows: auto 1fr; font-family: Arial, sans-serif; }
    header { padding: 10px 14px; background: #1c2024; border-bottom: 1px solid #343a40; }
    h1 { margin: 0; font-size: 16px; font-weight: 600; letter-spacing: 0; }
    main { min-height: 0; display: grid; place-items: center; overflow: hidden; }
    img { display: block; width: 100%; height: 100%; object-fit: contain; }
  </style>
</head>
<body>
  <header><h1>Hexapod Camera</h1></header>
  <main><img src="/stream.mjpg" alt="Live camera stream"></main>
</body>
</html>
"""


COMBINED_INDEX_PAGE = b"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Hexapod Live View</title>
  <style>
    * { box-sizing: border-box; }
    html, body { height: 100%; margin: 0; background: #0b0d0f; color: #f4f5f6; }
    body { display: grid; grid-template-rows: auto 1fr; font-family: Arial, sans-serif; }
    header { padding: 10px 14px; background: #1b1e21; border-bottom: 1px solid #3a3f44; }
    h1 { margin: 0; font-size: 16px; font-weight: 600; letter-spacing: 0; }
    main { min-height: 0; display: grid; grid-template-columns: minmax(0, 3fr) minmax(320px, 2fr); }
    section { min-width: 0; min-height: 0; overflow: hidden; }
    .camera { display: grid; place-items: center; background: #000; border-right: 1px solid #3a3f44; }
    .camera img { display: block; width: 100%; height: 100%; object-fit: contain; }
    .lidar { display: grid; grid-template-rows: auto minmax(0, 1fr); padding: 10px; }
    .telemetry { min-height: 54px; text-align: center; }
    #status { font-size: 15px; font-weight: 600; }
    #stats { margin-top: 5px; color: #9db8cc; font-size: 13px; }
    .ok { color: #4ade80; }
    .bad { color: #fb7185; }
    .plot { min-height: 0; display: grid; place-items: center; }
    canvas { display: block; width: min(100%, 72vh); height: auto; aspect-ratio: 1; background: #07131c; border: 1px solid #365063; }
    @media (max-width: 800px) {
      html, body { height: auto; min-height: 100%; }
      body { display: block; }
      main { display: grid; grid-template-columns: 1fr; }
      .camera { aspect-ratio: 16 / 9; border-right: 0; border-bottom: 1px solid #3a3f44; }
      .lidar { min-height: 520px; }
      canvas { width: min(100%, 460px); }
    }
  </style>
</head>
<body>
  <header><h1>Hexapod Live View</h1></header>
  <main>
    <section class="camera"><img src="/stream.mjpg" alt="Live camera stream"></section>
    <section class="lidar">
      <div class="telemetry"><div id="status" class="bad">Waiting for LiDAR data</div><div id="stats"></div></div>
      <div class="plot"><canvas id="view" width="800" height="800"></canvas></div>
    </section>
  </main>
  <script>
    const canvas = document.querySelector('#view');
    const context = canvas.getContext('2d');
    const statusEl = document.querySelector('#status');
    const statsEl = document.querySelector('#stats');

    function draw(data) {
      const width = canvas.width, height = canvas.height;
      const cx = width / 2, cy = height / 2, radius = width * .46;
      const maxRange = data.max_range_mm || 12000;
      context.clearRect(0, 0, width, height);
      context.strokeStyle = '#1d394b';
      context.fillStyle = '#8aa2b5';
      context.font = '13px Arial';
      context.textAlign = 'center';
      for (let ring = 1; ring <= 4; ring++) {
        context.beginPath();
        context.arc(cx, cy, radius * ring / 4, 0, Math.PI * 2);
        context.stroke();
        context.fillText((maxRange * ring / 4000).toFixed(1) + 'm', cx + 4, cy - radius * ring / 4 + 15);
      }
      context.strokeStyle = '#365063';
      context.beginPath();
      context.moveTo(cx - radius, cy); context.lineTo(cx + radius, cy);
      context.moveTo(cx, cy - radius); context.lineTo(cx, cy + radius);
      context.stroke();
      context.fillStyle = '#22d3ee';
      for (const point of data.points || []) {
        const angle = point.angle * Math.PI / 180;
        const distance = Math.min(point.distance_mm / maxRange, 1) * radius;
        context.beginPath();
        context.arc(cx + Math.sin(angle) * distance, cy - Math.cos(angle) * distance, 2.5, 0, Math.PI * 2);
        context.fill();
      }
      context.fillStyle = '#fbbf24';
      context.beginPath(); context.arc(cx, cy, 7, 0, Math.PI * 2); context.fill();
      statusEl.className = data.connected ? 'ok' : 'bad';
      statusEl.textContent = data.connected ? 'Live LiDAR scan' : (data.error || 'Waiting for LiDAR data');
      const nearest = data.nearest_mm == null ? '--' : (data.nearest_mm / 1000).toFixed(2) + ' m ' + data.nearest_direction;
      statsEl.textContent = `${data.point_count || 0} directions | ${data.samples_per_second || 0} samples/s | nearest ${nearest}`;
    }

    async function update() {
      try {
        const response = await fetch('/scan', {cache: 'no-store'});
        draw(await response.json());
      } catch (error) {
        statusEl.className = 'bad';
        statusEl.textContent = 'LiDAR telemetry unavailable';
      }
    }
    setInterval(update, 100);
    update();
  </script>
</body>
</html>
"""


class StreamingOutput(io.BufferedIOBase):
    """Keep the newest encoded JPEG and notify every connected browser."""

    def __init__(self):
        super().__init__()
        self.frame = None
        self.sequence = 0
        self.stopped = False
        self.condition = threading.Condition()

    def writable(self):
        return True

    def write(self, data):
        frame = bytes(data)
        with self.condition:
            self.frame = frame
            self.sequence += 1
            self.condition.notify_all()
        return len(frame)

    def stop(self):
        with self.condition:
            self.stopped = True
            self.condition.notify_all()


class StreamingHandler(server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.send_response(301)
            self.send_header("Location", "/index.html")
            self.end_headers()
            return

        if path == "/index.html":
            page = COMBINED_INDEX_PAGE if self.server.lidar_enabled else INDEX_PAGE
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(page)))
            self.end_headers()
            self.wfile.write(page)
            return

        if path == "/scan" and self.server.lidar_enabled:
            state = self.server.lidar_state
            if state is None:
                data = {
                    "connected": False,
                    "points": [],
                    "point_count": 0,
                    "samples_per_second": 0,
                    "nearest_mm": None,
                    "nearest_direction": None,
                    "max_range_mm": self.server.lidar_max_range_mm,
                    "error": "LiDAR is starting or unavailable",
                }
            else:
                data = state.snapshot()
            body = json.dumps(data, separators=(",", ":")).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if path != "/stream.mjpg":
            self.send_error(404)
            return

        self.send_response(200)
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header(
            "Content-Type",
            "multipart/x-mixed-replace; boundary=FRAME",
        )
        self.end_headers()

        output = self.server.output
        last_sequence = -1
        try:
            while True:
                with output.condition:
                    output.condition.wait_for(
                        lambda: output.stopped or output.sequence != last_sequence,
                        timeout=10.0,
                    )
                    if output.stopped:
                        return
                    if output.sequence == last_sequence or output.frame is None:
                        continue
                    frame = output.frame
                    last_sequence = output.sequence

                self.wfile.write(b"--FRAME\r\n")
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(frame)))
                self.end_headers()
                self.wfile.write(frame)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, message, *args):
        print(f"Browser {self.client_address[0]}: {message % args}")


class StreamingServer(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def parse_args():
    parser = argparse.ArgumentParser(
        description="View the Raspberry Pi camera from a browser on the same network."
    )
    parser.add_argument("--host", default="0.0.0.0", help="Address to listen on.")
    parser.add_argument("--port", type=int, default=8000, help="HTTP port.")
    parser.add_argument("--camera", type=int, default=0, help="Picamera2 camera index.")
    parser.add_argument("--width", type=int, default=1280, help="Stream width.")
    parser.add_argument("--height", type=int, default=720, help="Stream height.")
    parser.add_argument("--fps", type=float, default=20.0, help="Stream frame rate.")
    parser.add_argument("--hflip", action="store_true", help="Mirror horizontally.")
    parser.add_argument("--vflip", action="store_true", help="Mirror vertically.")
    args = parser.parse_args()

    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    if args.camera < 0:
        parser.error("camera must be zero or greater")
    if args.width <= 0 or args.height <= 0:
        parser.error("width and height must be positive")
    if args.width % 2 or args.height % 2:
        parser.error("width and height must be even numbers")
    if not 1.0 <= args.fps <= 60.0:
        parser.error("fps must be between 1 and 60")
    return args


def local_ip():
    """Return the address selected for normal outbound LAN traffic."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(("8.8.8.8", 80))
            return sock.getsockname()[0]
    except OSError:
        try:
            return socket.gethostbyname(socket.gethostname())
        except OSError:
            return "<pi-ip-address>"


def import_camera_stack():
    try:
        from libcamera import Transform
        from picamera2 import Picamera2
        from picamera2.encoders import MJPEGEncoder
        from picamera2.outputs import FileOutput
    except ImportError as error:
        raise RuntimeError(
            "Picamera2 is not installed. On Raspberry Pi OS run:\n"
            "  sudo apt update\n"
            "  sudo apt install python3-picamera2\n\n"
            f"Original import error: {error}"
        ) from error
    return Transform, Picamera2, MJPEGEncoder, FileOutput


class CameraWebStream:
    """Own a Picamera2 MJPEG encoder and its background HTTP server."""

    def __init__(
        self,
        host="0.0.0.0",
        port=8000,
        camera_index=0,
        width=1280,
        height=720,
        fps=20.0,
        hflip=False,
        vflip=False,
        buffer_count=4,
        startup_timeout=4.0,
        lidar_enabled=False,
        lidar_max_range_m=12.0,
    ):
        self.host = host
        self.port = port
        self.camera_index = camera_index
        self.width = width
        self.height = height
        self.fps = fps
        self.hflip = hflip
        self.vflip = vflip
        self.buffer_count = buffer_count
        self.startup_timeout = startup_timeout
        self.lidar_enabled = lidar_enabled
        self.lidar_max_range_m = lidar_max_range_m
        self.camera = None
        self.output = None
        self.httpd = None
        self.server_thread = None
        self.recording = False

    @property
    def url(self):
        display_host = local_ip() if self.host == "0.0.0.0" else self.host
        return f"http://{display_host}:{self.port}/"

    def start(self):
        if self.server_thread is not None:
            return self.url

        Transform, Picamera2, MJPEGEncoder, FileOutput = import_camera_stack()
        try:
            self.camera = Picamera2(self.camera_index)
            transform = Transform(hflip=self.hflip, vflip=self.vflip)
            configuration = self.camera.create_video_configuration(
                main={"size": (self.width, self.height), "format": "YUV420"},
                controls={"FrameRate": self.fps},
                transform=transform,
                buffer_count=self.buffer_count,
            )
            self.camera.configure(configuration)

            self.output = StreamingOutput()
            self.httpd = StreamingServer(
                (self.host, self.port),
                StreamingHandler,
            )
            self.httpd.output = self.output
            self.httpd.lidar_enabled = self.lidar_enabled
            self.httpd.lidar_state = None
            self.httpd.lidar_max_range_mm = self.lidar_max_range_m * 1000.0
            self.camera.start_recording(MJPEGEncoder(), FileOutput(self.output))
            self.recording = True
            deadline = time.monotonic() + self.startup_timeout
            with self.output.condition:
                while self.output.sequence == 0:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        raise RuntimeError(
                            "Camera produced no frames. Test `rpicam-hello -t 5000`; "
                            "if it reports the same Unicam error, inspect `dmesg` for "
                            "IMX500 firmware or CSI errors."
                        )
                    self.output.condition.wait(timeout=remaining)
            self.server_thread = threading.Thread(
                target=self.httpd.serve_forever,
                name="camera-web-stream",
                daemon=True,
            )
            self.server_thread.start()
            return self.url
        except Exception:
            self.stop()
            raise

    def set_lidar_state(self, state):
        """Attach a live ScanState to the existing camera HTTP server."""
        if self.httpd is not None:
            self.httpd.lidar_state = state

    def stop(self):
        if self.recording and self.camera is not None:
            self.camera.stop_recording()
            self.recording = False

        if self.output is not None:
            self.output.stop()

        if self.httpd is not None:
            if self.server_thread is not None and self.server_thread.is_alive():
                self.httpd.shutdown()
                self.server_thread.join(timeout=3.0)
            self.httpd.server_close()

        if self.camera is not None:
            self.camera.close()

        self.server_thread = None
        self.httpd = None
        self.output = None
        self.camera = None


def main():
    args = parse_args()
    stream = CameraWebStream(
        host=args.host,
        port=args.port,
        camera_index=args.camera,
        width=args.width,
        height=args.height,
        fps=args.fps,
        hflip=args.hflip,
        vflip=args.vflip,
    )
    try:
        print(f"Camera stream: {stream.start()}")
        print("Press Ctrl+C to stop.")
        while True:
            threading.Event().wait(3600)
    except KeyboardInterrupt:
        print("\nStopping camera stream.")
    except Exception as error:
        print(f"Unable to start camera stream: {error}", file=sys.stderr)
        return 1
    finally:
        stream.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
