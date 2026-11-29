"""Compare every installed C Python file with its source file (SHA256); write install_check.json."""
import hashlib
import json
from pathlib import Path
import sys

c = Path(sys.argv[1])
out = Path(sys.argv[2])
site = c / "06_experiments/mission_integration_20261124/members/yuxuan_lu/localization/install/g13_mission/lib/python3.12/site-packages"
mapping = {"g13_mission": c / "03_src/ros/g13_mission/g13_mission",
           "g13_mission_logic": c / "03_src/mission_control",
           "g13_frontiers": c / "03_src/frontiers",
           "g13_target_register": c / "03_src/target_register"}
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
rows, mismatched = [], []
for name, source in mapping.items():
    for installed in sorted((site / name).glob("*.py")):
        original = source / installed.name
        row = dict(installed=f"{name}/{installed.name}", sha256=sha(installed),
                   source_exists=original.exists(), match=original.exists() and sha(original) == sha(installed))
        rows.append(row)
        if not row["match"]:
            mismatched.append(row["installed"])
out.write_text(json.dumps(dict(files=len(rows), mismatched=mismatched, rows=rows), indent=2) + "\n")
print("installed files", len(rows), "mismatched", mismatched)
