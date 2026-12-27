"""UDP CSI + UWB telemetry protocol (aerorf_csi_v1) for ESP32-S3 swarm nodes."""
import json
import socket
import threading
import time

REQUIRED_KEYS = ("node_id", "ts_us", "channel", "rssi", "csi_iq")


def encode_csi_packet(node_id: str, ts_us: int, channel: int, rssi: int, csi_iq: list,
                      uwb_ranges: dict = None) -> bytes:
    """Serialize a single ESP32-S3 CSI + optional UWB ranging packet to UTF-8 JSON bytes."""
    payload = {
        "schema": "aerorf_csi_v1",
        "node_id": str(node_id),
        "ts_us": int(ts_us),
        "channel": int(channel),
        "rssi": int(rssi),
        "csi_iq": [int(v) for v in csi_iq],
        "uwb_ranges_m": {str(k): round(float(v), 3) for k, v in (uwb_ranges or {}).items()},
    }
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


def decode_csi_packet(raw: bytes) -> dict:
    pkt = json.loads(raw.decode("utf-8"))
    for k in REQUIRED_KEYS:
        if k not in pkt:
            raise ValueError(f"CSI packet missing required field: {k}")
    iq = pkt["csi_iq"]
    if not isinstance(iq, list) or len(iq) < 4 or len(iq) % 2 != 0:
        raise ValueError("csi_iq must be an even-length list of interleaved [imag, real] ints.")
    # Compute amplitude and wrapped phase per subcarrier
    amps = []
    phases = []
    import math
    for i in range(0, len(iq), 2):
        im, re = float(iq[i]), float(iq[i + 1])
        amps.append(math.hypot(re, im))
        phases.append(math.atan2(im, re))
    pkt["subcarrier_amp"] = amps
    pkt["subcarrier_phase"] = phases
    return pkt


class CsiUdpServer:
    """Threaded UDP collector that buffers decoded packets from ESP32-S3 swarm nodes."""

    def __init__(self, host: str = "0.0.0.0", port: int = 5500, max_buffer: int = 500):
        self.host = host
        self.port = port
        self.max_buffer = max_buffer
        self.sock = None
        self.packets = []
        self.errors = 0
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((self.host, self.port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]  # Resolves ephemeral port when port=0
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="AeroRF-UDP", daemon=True)
        self._thread.start()
        return self

    def _loop(self):
        while not self._stop.is_set():
            try:
                data, _addr = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                pkt = decode_csi_packet(data)
                self.packets.append(pkt)
                if len(self.packets) > self.max_buffer:
                    self.packets.pop(0)
            except Exception:
                self.errors += 1

    def stop(self):
        self._stop.set()
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def send_mock_burst(target_host: str = "127.0.0.1", target_port: int = 5500,
                    node_id: str = "D1", count: int = 5):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        for i in range(count):
            iq = [((i * 3 + k) % 24) - 12 for k in range(16)]
            pkt = encode_csi_packet(node_id, int(time.time() * 1e6), 36, -54, iq, {"D2": 8.01})
            sock.sendto(pkt, (target_host, target_port))
    finally:
        sock.close()
