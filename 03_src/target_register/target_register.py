"""ROS-independent target register. Coordinates and evidence come from upstream."""

from dataclasses import asdict, dataclass, replace
import json
import csv
import math
from pathlib import Path


@dataclass(frozen=True)
class Confirmation:
    """Evidence summary supplied by confirmation control, not a raw detection.

    valid_detection_count must count distinct valid observations in one
    confirmation attempt. The register does not accumulate raw detections.
    confirmed_at is seconds on the mission's agreed clock.
    """

    target_id: int | str
    valid_detection_count: int
    transform_valid: bool
    frame_id: str
    x: float
    y: float
    confirmed_at: float
    class_label: str = ""
    z: float = 0.0
    image_ref: str = ""
    image_refs: tuple[str, ...] = ()
    confirm_source: str | None = None
    confirm_distance_m: float | None = None


@dataclass(frozen=True)
class TargetRecord:
    target_id: int | str
    x: float
    y: float
    frame_id: str
    first_confirmed_at: float
    valid_detection_count: int
    class_label: str = ""
    z: float = 0.0
    image_ref: str = ""
    image_refs: tuple[str, ...] = ()
    localization_epoch: int = 0
    jumps_since_registration: int = 0
    confirm_source: str | None = None
    confirm_distance_m: float | None = None


@dataclass(frozen=True)
class RegistrationResult:
    accepted: bool
    reason: str


def _finite_number(value: object) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


class TargetRegister:
    def __init__(self, required_ids, *, min_valid_detections: int, required_classes=None):
        ids = tuple(required_ids)
        if not ids or any(not _valid_id(i) for i in ids):
            raise ValueError("required_ids must contain non-negative integers or nonempty strings")
        if len(set(ids)) != len(ids):
            raise ValueError("required_ids must not contain duplicates")
        if type(min_valid_detections) is not int or min_valid_detections < 1:
            raise ValueError("min_valid_detections must be a positive integer")
        self._required_ids = frozenset(ids)
        self._min_valid_detections = min_valid_detections
        self._records: dict[int | str, TargetRecord] = {}
        self.localization_epoch = 0
        self._required_classes = dict(required_classes or {})
        if set(self._required_classes) - self._required_ids:
            raise ValueError("class inventory contains an unexpected ID")

    def note_localization_jump(self):
        """Keep the coordinates measured at registration, including in the B CSV."""
        self.localization_epoch += 1
        self._records = {key: replace(record, jumps_since_registration=record.jumps_since_registration + 1)
                         for key, record in self._records.items()}

    def register(self, evidence: Confirmation) -> RegistrationResult:
        """Accept a qualified required ID once; preserve its first record."""
        if not _valid_id(evidence.target_id) or evidence.target_id not in self._required_ids:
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
        if not all(_finite_number(v) for v in (evidence.x, evidence.y, evidence.z)):
            return RegistrationResult(False, "invalid_position")
        if not _finite_number(evidence.confirmed_at) or evidence.confirmed_at < 0:
            return RegistrationResult(False, "invalid_time")
        if type(evidence.target_id) is str:
            if not isinstance(evidence.class_label, str) or not evidence.class_label.strip():
                return RegistrationResult(False, "missing_class")
            if not isinstance(evidence.image_ref, str) or not evidence.image_ref.strip():
                return RegistrationResult(False, "missing_image_ref")
        expected = self._required_classes.get(evidence.target_id)
        if expected is not None and evidence.class_label != expected:
            return RegistrationResult(False, "wrong_class")
        self._records[evidence.target_id] = TargetRecord(
            evidence.target_id, evidence.x, evidence.y, evidence.frame_id,
            evidence.confirmed_at, count, evidence.class_label, evidence.z,
            evidence.image_ref, tuple(evidence.image_refs), self.localization_epoch,
            confirm_source=evidence.confirm_source, confirm_distance_m=evidence.confirm_distance_m,
        )
        return RegistrationResult(True, "registered")

    @property
    def records(self) -> tuple[TargetRecord, ...]:
        return tuple(self._records[i] for i in sorted(self._records, key=_id_key))

    @property
    def missing_ids(self) -> tuple[int | str, ...]:
        return tuple(sorted(self._required_ids - self._records.keys(), key=_id_key))

    @property
    def complete(self) -> bool:
        return not self.missing_ids

    def save_json(self, path: str | Path) -> None:
        """Save a snapshot; caller chooses the path and handles I/O errors."""
        payload = {
            "schema_version": 2,
            "required_ids": sorted(self._required_ids, key=_id_key),
            "min_valid_detections": self._min_valid_detections,
            "runtime_complete": self.complete,
            "missing_ids": list(self.missing_ids),
            "records": [asdict(record) for record in self.records],
        }
        Path(path).write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )

    def save_csv(self, path: str | Path) -> None:
        """Export accepted IDs verbatim; identity is never remapped at runtime."""
        rows = []
        for r in self.records:
            if not r.class_label or not r.image_ref:
                raise ValueError("B CSV requires class_label and image_ref, including legacy records")
            rows.append([r.target_id, r.class_label,
                         r.first_confirmed_at, r.x, r.y, r.z, r.frame_id, r.image_ref])
        with Path(path).open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["target_id", "class_label", "stamp", "x", "y", "z", "frame_id", "image_ref"])
            writer.writerows(rows)


def _valid_id(value):
    return (type(value) is int and value >= 0) or (type(value) is str and bool(value.strip()))


def _id_key(value):
    return (0, value) if type(value) is int else (1, value)
