"""JSONL session recorder & deterministic replayer for CSI + label captures."""
import json
from pathlib import Path
import time


class SessionRecorder:
    """Append-only JSONL writer for synchronized ESP32-S3 CSI + optional pose/label frames."""

    def __init__(self, out_path: Path, metadata: dict = None):
        self.path = Path(out_path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.count = 0
        self._fh = self.path.open("w", encoding="utf-8")
        if metadata:
            self._fh.write(json.dumps({"_meta": metadata, "recorded_at": time.time()}) + "\n")
            self._fh.flush()

    def write_packet(self, packet: dict):
        self._fh.write(json.dumps(packet, separators=(",", ":")) + "\n")
        self.count += 1
        if self.count % 20 == 0:
            self._fh.flush()

    def close(self) -> int:
        self._fh.close()
        return self.count

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()


def replay_session(path: Path) -> tuple:
    """Return (metadata_dict, list_of_packets) from a recorded JSONL session."""
    meta = {}
    packets = []
    with Path(path).open(encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            obj = json.loads(line)
            if "_meta" in obj:
                meta = obj["_meta"]
            else:
                packets.append(obj)
    return meta, packets
