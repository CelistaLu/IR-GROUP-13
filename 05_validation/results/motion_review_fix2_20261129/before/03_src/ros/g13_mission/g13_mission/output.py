"""Ordered background disk writer; ROS callbacks never wait for disk completion."""
from dataclasses import asdict, is_dataclass
from enum import Enum
import json
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import yaml


def plain(value):
    if is_dataclass(value):
        return plain(asdict(value))
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list, set)):
        return [plain(v) for v in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


class Output:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="mission_output")
        self.errors = []
        for name in ("transitions", "events", "nav_goals", "observations", "telemetry", "adapter"):
            (self.directory / (name + ".jsonl")).touch()

    def submit(self, function, *args):
        future = self.worker.submit(function, *args)
        def done(f):
            if f.exception() is not None:
                self.errors.append(str(f.exception()))
        future.add_done_callback(done)
        return future

    def log(self, name, value):
        row = plain(value)
        def append():
            with (self.directory / (name + ".jsonl")).open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(row, allow_nan=False) + "\n")
        self.submit(append)

    def json(self, name, value):
        row = plain(value)
        return self.submit((self.directory / name).write_text,
                           json.dumps(row, indent=2, allow_nan=False) + "\n", "utf-8")

    def final(self, summary, register, grid):
        def save():
            register.save_csv(self.directory / "targets.csv")
            register.save_json(self.directory / "targets.json")
            if grid is not None:
                data, resolution, origin = grid
                np.save(self.directory / "final_map.npy", data)
                pixels = np.where(data < 0, 205, np.where(data >= 65, 0, 254)).astype(np.uint8)
                height, width = data.shape
                (self.directory / "final_map.pgm").write_bytes(
                    f"P5\n{width} {height}\n255\n".encode() + np.flipud(pixels).tobytes())
                (self.directory / "final_map.yaml").write_text(yaml.safe_dump({
                    "image": "final_map.pgm", "mode": "trinary", "resolution": resolution,
                    "origin": list(origin), "negate": 0, "occupied_thresh": .65, "free_thresh": .196}))
                (self.directory / "final_map.json").write_text(json.dumps({
                    "resolution": resolution, "origin": list(origin[:2]),
                    "orientation": [0., 0., float(np.sin(origin[2]/2)), float(np.cos(origin[2]/2))],
                    "frame_id": "map"}))
            summary["output_errors"] = list(self.errors)
            (self.directory / "summary.json").write_text(json.dumps(plain(summary), indent=2, allow_nan=False) + "\n")
        return self.submit(save)

    def close(self):
        self.worker.shutdown(wait=True)  # Called ONLY after executor has stopped.
