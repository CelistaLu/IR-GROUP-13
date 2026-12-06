# Laser pose refit by Yutian Wu

Wu used one script to ask how much registration error remained after fitting the robot pose to the known simulation geometry. His [6 December handover](laser_pose_refit_20261206.zip) includes the original program, the per-frame outputs, the alternate angle results and the additional E04 diagnostics. The [script in the repository](../../tools/wu/laser_refit.py) is byte-identical to his file. The archive preserves his working notes and their historical paths. Use the commands on this page for the submission tree.

## Coverage and interpretation

| Records | Runs | Registrations | Above 10 cm before | Above 10 cm after | Median before → after |
|---|---:|---:|---:|---:|---:|
| All Loop and additional Blocked | 18 | 95 | 19 | 0 | 6.34 → 2.37 cm |
| Original Blocked from Ren | 6 | 27 | 5 | 0 | 4.25 → 1.38 cm |
| Combined | 24 | 122 | 24 | 0 | 5.70 → 2.02 cm |

The medians in the [saved summary](summary.json) use the last of three frames for each registration. The combined median is computed from all 122 records. The largest refitted error was 7.12 cm on the last frame and 7.29 cm over all 366 frames. Seven errors increased but remained inside 10 cm. All 36 Branch registrations were already within 10 cm and were outside this analysis. The two different sets of 24 are the runs in the diagnostic and the registrations originally above 10 cm.

The script constructs a 1 cm distance grid from the collision geometry at laser height. It uses the recorded transforms to initialise a planar pose and minimises the distances from transformed laser returns to surfaces with a robust loss. It applies that correction to the registered sign, keeping the relative sign observation fixed. Known geometry is available for offline analysis. All policy comparisons use the original poses. The refit is a diagnostic and cannot establish a policy effect or identify why the pose estimate drifted.

For E04 in the second original Blocked Proposed run, Wu obtained 1.68 cm and the [independent fit](../notes/D12.md) gave 1.67 cm. The official error remains 16.45 cm. The failed 15.04 cm estimate remains in the independent audit. Wu's tests did not establish its precise cause. The independent fit and Wu’s run use the same recorded observations.

## Check or rerun

From the repository root, `python3 tools/wu_check.py` checks the archive and script hashes, the original formal positions and board identities and prints the summary. The default report reproduction command performs this check. To repeat the numerical fitting, use Ubuntu with ROS 2 Jazzy, the MCAP storage plugin, NumPy and SciPy.

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/wu_check.py --rerun
python3 tools/wu_check.py --rerun --alternate-angle
```

The second run uses Wu’s alternate angular increment of 6.28/360. The maximum error on any frame then reaches 8.38 cm. To save all frames, add `--write-frames /tmp/new_frames.jsonl` with a new filename. The program compares all 366 errors to Wu's output for the selected angle and checks the 10 cm decisions. It allows up to 0.05 cm numerical difference per frame for this reproduction check. The comparison tolerance does not affect scoring.

## Input provenance and validation

The [compact inputs](clips.zip) contain the recorded scans at the 366 image timestamps, bracketing transforms, the two archived world descriptions, target records, observations and the correspondences from the 25 cm evaluation. The small MCAPs copy the original serialised messages and timestamps. They cover the confirmation frames only. The [manifest](clips.json) records SHA-256 for the full inputs and the individual compact files. The 24 full bags remain in the team’s original archives.

Codex ran Wu's unchanged program on the full 24 bags and on the compact inputs in the same Ubuntu Jazzy VM. The 122 JSON records were byte-identical after sorting by run and target. Against Wu's supplied output the maximum absolute difference in a frame error was 0.00233 cm or less. All 10 cm decisions agreed. The alternate-angle rerun on the compact inputs differed from Wu’s alternate results by less than 0.0013 cm. No new simulation trials were added.

To rebuild the inputs, install the Python package `mcap==1.7.0` in a separate environment. Set REPO to the absolute repository path. Run the following commands from an empty directory using the original archives. The hashes of the source archives are also recorded in the D12 audit.

```bash
python3 "$REPO/tools/wu/prepare.py" /path/to/Robotics_v4_36runs_complete.zip /path/to/d_v4_12runs_full_records.tar.gz
python3 "$REPO/tools/wu/clips.py" clips.zip
diff clips.json "$REPO/evidence/wu/clips.json"
```

Rebuilding the MCAP container with different compression library versions can change container hashes. The ordinary rerun uses the supplied, hash-checked inputs.
