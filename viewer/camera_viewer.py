#!/usr/bin/env python3
"""Reference Python MJPEG host viewer for zzdds-pico-camera-demo (Spec 3 §6).

Subscribes to `CameraFrame` (`zzdds_demo::CameraFrame`, RELIABLE, KEEP_LAST(1)),
validates and fully decodes every JPEG frame with Pillow before relaying to a
local HTTP MJPEG stream (http://127.0.0.1:8080/), and prints 1 Hz metrics.

Run (after `python3 viewer/build_gen.py`):
  PYTHONPATH=../zzdds/zig-out/python:viewer/gen_py \
  LD_LIBRARY_PATH=../zzdds/zig-out/lib \
  python3 viewer/camera_viewer.py [--peer <pico-ip>:7410 --no-multicast]
"""
from __future__ import annotations

import argparse
import io
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image

VIEWER_DIR = Path(__file__).resolve().parent
GEN_DIR = VIEWER_DIR / "gen_py"
if str(GEN_DIR) not in sys.path:
    sys.path.insert(0, str(GEN_DIR))

from zzdds import DDS, ext  # noqa: E402
from camera_frame_zzdds import (  # noqa: E402
    zzdds_demo_CameraFrameDataReader as CameraFrameDataReader,
    zzdds_demo_CameraFrameTypeSupport as CameraFrameTypeSupport,
)
import zidl_cdr  # noqa: E402


class FrameHub:
    """Thread-safe latest-decoded-JPEG holder for HTTP MJPEG clients."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._latest_jpeg: bytes | None = None
        self._version = 0
        self.forwarded_frames = 0
        self.closed = False

    def publish(self, jpeg_bytes: bytes) -> None:
        with self._cond:
            self._latest_jpeg = jpeg_bytes
            self._version += 1
            self._cond.notify_all()

    def close(self) -> None:
        with self._cond:
            self.closed = True
            self._cond.notify_all()

    def wait_next(self, last_version: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self._cond:
            if not self.closed and self._version == last_version:
                self._cond.wait(timeout=timeout)
            return self._version, self._latest_jpeg


def make_http_handler(hub: FrameHub):
    class MjpegHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:  # noqa: A002
            return

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                body = (
                    b"<!doctype html><html><head><title>zzdds Pico 2 W Camera</title></head>"
                    b"<body style='background:#111;color:#eee;font-family:sans-serif;text-align:center'>"
                    b"<h2>zzdds Pico 2 W Camera Stream</h2>"
                    b"<img src='/stream.mjpg' style='max-width:95vw;border:2px solid #444'/>"
                    b"</body></html>"
                )
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                self.end_headers()
                ver = 0
                try:
                    while not hub.closed:
                        next_ver, frame = hub.wait_next(ver, timeout=1.0)
                        if frame is None or next_ver == ver:
                            continue
                        ver = next_ver
                        self.wfile.write(b"--FRAME\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        hub.forwarded_frames += 1
                except (BrokenPipeError, ConnectionResetError):
                    return
                return

            self.send_error(404)

    return MjpegHandler


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="zzdds Pico 2 W CameraFrame MJPEG viewer")
    p.add_argument("--domain", type=int, default=0, help="DDS domain ID (default 0)")
    p.add_argument("--peer", action="append", default=[], help="Initial peer host:port (repeatable)")
    p.add_argument("--iface", action="append", default=[], help="Network interface allowlist (repeatable, e.g. eno1)")
    p.add_argument("--no-multicast", action="store_true", help="Disable SPDP multicast (Gate A/M3 unicast)")
    p.add_argument("--no-shmem", action="store_true", help="Disable shared-memory transport (force UDP)")
    p.add_argument("--camera-id", type=str, default=None, help="Hex camera_id to follow (e.g. 0xcafebabe)")
    p.add_argument("--host", type=str, default="127.0.0.1", help="HTTP bind address (default 127.0.0.1)")
    p.add_argument("--port", type=int, default=8080, help="HTTP MJPEG port (default 8080)")
    p.add_argument("--no-http", action="store_true", help="Disable HTTP MJPEG server (headless mode)")
    p.add_argument("--save-frame", type=str, default=None, help="Optional path to save the first decoded JPEG frame")
    p.add_argument("--max-frames", type=int, default=0, help="Exit 0 after decoding N valid frames (0 = run forever)")
    p.add_argument("--timeout", type=float, default=0.0, help="Optional timeout in seconds (0 = no timeout)")
    return p.parse_args()


def main() -> int:
    args = parse_args()
    selected_camera: int | None = int(args.camera_id, 16) if args.camera_id else None
    seen_other_cameras: set[int] = set()

    factory = ext.DomainParticipantFactory.create()
    if factory is None:
        print("FAIL: DomainParticipantFactory.create() failed", file=sys.stderr)
        return 1

    cfg = ext.DomainParticipantConfig()
    cfg.participant.name = "camera-mjpeg-viewer"
    cfg.participant.lease_duration_ms = 5000
    cfg.participant.announcement_period_ms = 1000
    cfg.discovery.multicast_enabled = not args.no_multicast
    if args.peer:
        cfg.discovery.initial_peers = list(args.peer)
    if args.iface:
        cfg.transport.udp.interfaces = list(args.iface)
    if args.no_multicast:
        cfg.transport.udp.participant_id = 0
        cfg.transport.udp.ipv6_enabled = False
    if args.no_shmem:
        cfg.transport.shmem.enabled = False

    if factory.set_default_participant_config(cfg) != DDS.RETCODE_OK:
        print("FAIL: set_default_participant_config failed", file=sys.stderr)
        return 1
    readback = ext.DomainParticipantConfig()
    if factory.get_default_participant_config(readback) != DDS.RETCODE_OK:
        print("FAIL: get_default_participant_config failed", file=sys.stderr)
        return 1
    if readback.participant.lease_duration_ms != 5000 or readback.participant.announcement_period_ms != 1000:
        print("FAIL: lease/announcement config mismatch", file=sys.stderr)
        return 1

    dp = factory.create_participant_ex(args.domain, None, None, 0, cfg)
    if dp is None:
        print("FAIL: create_participant_ex failed", file=sys.stderr)
        return 1

    if CameraFrameTypeSupport.register(dp, "zzdds_demo::CameraFrame") != DDS.RETCODE_OK:
        print("FAIL: register CameraFrameTypeSupport failed", file=sys.stderr)
        return 1

    topic = dp.create_topic("CameraFrame", "zzdds_demo::CameraFrame", None, None, 0)
    sub = dp.create_subscriber(None, None, 0)
    rqos = DDS.DataReaderQos()
    sub.get_default_datareader_qos(rqos)
    rqos.reliability.kind = DDS.ReliabilityQosPolicyKind.RELIABLE_RELIABILITY_QOS
    rqos.history.kind = DDS.HistoryQosPolicyKind.KEEP_LAST_HISTORY_QOS
    rqos.history.depth = 1
    raw_reader = sub.create_datareader(topic, rqos, None, 0)
    if raw_reader is None:
        print("FAIL: create_datareader failed", file=sys.stderr)
        return 1
    reader = CameraFrameDataReader(raw_reader)

    hub = FrameHub()
    httpd: ThreadingHTTPServer | None = None
    if not args.no_http:
        httpd = ThreadingHTTPServer((args.host, args.port), make_http_handler(hub))
        server_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        server_thread.start()
        print(f"MJPEG viewer ready at http://{args.host}:{args.port}/ (domain={args.domain}, multicast={not args.no_multicast})", flush=True)
    else:
        print(f"Headless viewer ready (domain={args.domain}, multicast={not args.no_multicast})", flush=True)

    stop = False

    def handle_sig(_signum, _frame) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    start_ts = time.monotonic()
    last_report_ts = start_ts
    decoded_total = 0
    decoded_window = 0
    forwarded_prev = 0
    decode_errors = 0
    seq_gaps = 0
    last_seq: int | None = None
    last_bytes = 0
    last_dims = (0, 0)

    exit_code = 0
    try:
        while not stop:
            now = time.monotonic()
            if args.timeout > 0 and (now - start_ts) >= args.timeout:
                if args.max_frames > 0 and decoded_total < args.max_frames:
                    print(f"FAIL: timed out after {args.timeout:.1f}s (decoded={decoded_total}/{args.max_frames})", file=sys.stderr)
                    exit_code = 1
                break

            try:
                s = reader.take()
            except zidl_cdr.CdrError as exc:
                decode_errors += 1
                print(f"WARN: CDR decode error on sample (ignoring): {exc}", file=sys.stderr, flush=True)
                continue

            if s is not None and not s.valid_data:
                if s.instance_state == DDS.NOT_ALIVE_NO_WRITERS_INSTANCE_STATE:
                    cam_str = f"0x{selected_camera:08x}" if selected_camera is not None else "unknown"
                    print(f"Camera {cam_str} went offline (NOT_ALIVE_NO_WRITERS); waiting for reconnect...", flush=True)
                    last_seq = None
                elif s.instance_state == DDS.NOT_ALIVE_DISPOSED_INSTANCE_STATE:
                    cam_str = f"0x{selected_camera:08x}" if selected_camera is not None else "unknown"
                    print(f"Camera {cam_str} disposed (NOT_ALIVE_DISPOSED); waiting for reconnect...", flush=True)
                    last_seq = None
                continue

            if s is not None and s.valid_data:
                frame = s.data
                cam_id = int(frame.camera_id)
                if selected_camera is None:
                    selected_camera = cam_id
                    print(f"Locked onto camera_id=0x{cam_id:08x}", flush=True)
                elif cam_id != selected_camera:
                    if cam_id not in seen_other_cameras:
                        seen_other_cameras.add(cam_id)
                        print(f"Ignoring additional discovered camera_id=0x{cam_id:08x}", flush=True)
                    continue

                if last_seq is not None and frame.frame_seq > last_seq + 1:
                    seq_gaps += frame.frame_seq - last_seq - 1
                last_seq = int(frame.frame_seq)

                jpeg_bytes = bytes(frame.jpeg_data)
                try:
                    img = Image.open(io.BytesIO(jpeg_bytes))
                    img.load()
                    last_dims = img.size
                except Exception as exc:
                    decode_errors += 1
                    print(f"WARN: corrupt JPEG seq={frame.frame_seq} bytes={len(jpeg_bytes)}: {exc}", file=sys.stderr, flush=True)
                    continue

                decoded_total += 1
                decoded_window += 1
                last_bytes = len(jpeg_bytes)
                if args.save_frame and decoded_total == 1:
                    Path(args.save_frame).write_bytes(jpeg_bytes)
                    print(f"Saved first decoded JPEG ({len(jpeg_bytes)} bytes, {last_dims[0]}x{last_dims[1]}) to {args.save_frame}", flush=True)
                hub.publish(jpeg_bytes)

                if args.max_frames > 0 and decoded_total >= args.max_frames:
                    print(
                        f"PASS: decoded {decoded_total} valid JPEGs from camera_id=0x{selected_camera:08x} "
                        f"dims={last_dims[0]}x{last_dims[1]} last_bytes={last_bytes} decode_errors={decode_errors} seq_gaps={seq_gaps}",
                        flush=True,
                    )
                    break
            else:
                time.sleep(0.005)

            if now - last_report_ts >= 1.0:
                dt = now - last_report_ts
                decoded_fps = decoded_window / dt
                fwd_now = hub.forwarded_frames
                forwarded_fps = (fwd_now - forwarded_prev) / dt
                forwarded_prev = fwd_now
                decoded_window = 0
                last_report_ts = now
                cam_str = f"0x{selected_camera:08x}" if selected_camera is not None else "none"
                print(
                    f"metrics cam={cam_str} decoded_fps={decoded_fps:.2f} forwarded_fps={forwarded_fps:.2f} "
                    f"total={decoded_total} decode_errors={decode_errors} seq_gaps={seq_gaps} "
                    f"bytes={last_bytes} dims={last_dims[0]}x{last_dims[1]}",
                    flush=True,
                )
    finally:
        hub.close()
        if httpd is not None:
            httpd.shutdown()
        dp.delete_contained_entities()
        factory.delete_participant(dp)

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
