"""Run a simulated mission. The threshold of three is illustrative only."""

from pathlib import Path
from target_register import Confirmation, TargetRegister


def main():
    register = TargetRegister([3, 7, 12], min_valid_detections=3)
    events = [
        ("ID 7 seen once", Confirmation(7, 1, True, "map", 4.2, 1.8, 1.0)),
        ("ID 7 transform unavailable", Confirmation(7, 3, False, "map", 4.2, 1.8, 2.0)),
        ("ID 7 confirmed", Confirmation(7, 3, True, "map", 4.2, 1.8, 3.0)),
        ("ID 7 seen again", Confirmation(7, 4, True, "map", 4.3, 1.9, 4.0)),
        ("Unrequested ID 99", Confirmation(99, 3, True, "map", 1.0, 1.0, 5.0)),
        ("ID 3 confirmed", Confirmation(3, 3, True, "map", 2.0, 3.5, 6.0)),
        ("ID 12 confirmed", Confirmation(12, 3, True, "map", -1.0, 5.0, 7.0)),
    ]
    for label, evidence in events:
        result = register.register(evidence)
        print(f"{label}: {result.reason}; progress={len(register.records)}/3; "
              f"missing={register.missing_ids}; complete={register.complete}")
    output = Path(__file__).resolve().parents[2] / "05_validation/results/simulated_target_records.json"
    register.save_json(output)
    print(f"Saved: {output}")


if __name__ == "__main__":
    main()
