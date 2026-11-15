"""ROS-independent target register. Coordinates and evidence come from upstream."""

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Confirmation:
    """Evidence summary supplied by confirmation control, not a raw detection.

    valid_detection_count must count distinct valid observations in one
    confirmation attempt. The register does not accumulate raw detections.
    confirmed_at is seconds on the mission's agreed clock.
    """

    target_id: int
    valid_detection_count: int
    transform_valid: bool
    frame_id: str
    x: float
    y: float
    confirmed_at: float


@dataclass(frozen=True)
class TargetRecord:
    target_id: int
    x: float
    y: float
    frame_id: str
    first_confirmed_at: float
    valid_detection_count: int


@dataclass(frozen=True)
class RegistrationResult:
    accepted: bool
    reason: str


def _finite_number(value: object) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


class TargetRegister:
    def __init__(self, required_ids, *, min_valid_detections: int):
        ids = tuple(required_ids)
        if not ids or any(type(i) is not int or i < 0 for i in ids):
            raise ValueError("required_ids must contain non-negative integer IDs")
        if len(set(ids)) != len(ids):
            raise ValueError("required_ids must not contain duplicates")
        if type(min_valid_detections) is not int or min_valid_detections < 1:
            raise ValueError("min_valid_detections must be a positive integer")
        self._required_ids = frozenset(ids)
        self._min_valid_detections = min_valid_detections
        self._records: dict[int, TargetRecord] = {}

    def register(self, evidence: Confirmation) -> RegistrationResult:
        """Accept a qualified required ID once; preserve its first record."""
        if type(evidence.target_id) is not int or evidence.target_id not in self._required_ids:
            return RegistrationResult(False, "unexpected_id")
        if evidence.target_id in self._records:
            return RegistrationResult(False, "already_registered")
        count = evidence.valid_detection_count
        if type(count) is not int or count < 0:
            return RegistrationResult(False, "invalid_detection_count")
        if count < self._min_valid_detections:
            return RegistrationResult(False, "insufficient_detections")
        if evidence.transform_valid is not True:
            return RegistrationResult(False, "invalid_transform")
        if evidence.frame_id != "map":
            return RegistrationResult(False, "invalid_frame")
        if not all(_finite_number(v) for v in (evidence.x, evidence.y)):
            return RegistrationResult(False, "invalid_position")
        if not _finite_number(evidence.confirmed_at) or evidence.confirmed_at < 0:
            return RegistrationResult(False, "invalid_time")
        self._records[evidence.target_id] = TargetRecord(
            evidence.target_id, evidence.x, evidence.y, evidence.frame_id,
            evidence.confirmed_at, count,
        )
        return RegistrationResult(True, "registered")

    @property
    def records(self) -> tuple[TargetRecord, ...]:
        return tuple(self._records[i] for i in sorted(self._records))

    @property
    def missing_ids(self) -> tuple[int, ...]:
        return tuple(sorted(self._required_ids - self._records.keys()))

    @property
    def complete(self) -> bool:
        return not self.missing_ids

    def save_json(self, path: str | Path) -> None:
        """Save a snapshot; caller chooses the path and handles I/O errors."""
        payload = {
            "schema_version": 1,
            "required_ids": sorted(self._required_ids),
            "min_valid_detections": self._min_valid_detections,
            "runtime_complete": self.complete,
            "missing_ids": list(self.missing_ids),
            "records": [asdict(record) for record in self.records],
        }
        Path(path).write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
