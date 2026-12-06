# Autonomous sign inspection in unknown corridors

Group 13's simulated TurtleBot3 starts with an empty map and a required count for each sign class. It explores an underground passage, confirms EXIT, VALVE and ELECTRIC signs with a camera, and returns their 3-D map positions and evidence images. We compare keeping a frontier goal with replacing it when the laser has already mapped much of the destination.

The [four-page technical report](report/Group13_Technical_Report.pdf) and [group declaration of AI use](report/Group13_AI_Use_Declaration.pdf) accompany this code. The [evidence index](evidence/notes/README.md) explains the figure inputs and the offline analyses. The saved [Table I](evidence/notes/table1.csv) and [Table II](evidence/notes/table2.csv) can be compared with the regenerated files in `derived/`.

## Get the code

The final submission is on `main`. The `review/submission-v4` branch points to the same commit at release. With repository access, use the following commands in a new directory. The handover file START_HERE.txt identifies the exact submission commit.

```bash
git clone --branch main --single-branch https://github.com/CelistaLu/IR-GROUP-13.git
cd IR-GROUP-13
```

The group package also includes a self-contained Git bundle with both branches. To clone from that file offline, follow START_HERE.txt. Installing dependencies on a new machine may require network access.


Use this directory as the repository root. All inputs needed for the two result tables are included. The quickest check is the archived analysis below. The live route needs a Linux ROS installation. Commands assume Bash, a fresh terminal and a working directory at the repository root.

## Reproduce Tables I and II and Figure 3

With Python 3.12 and the [offline dependencies](requirements-offline.txt) installed, run

```bash
python3 tools/reproduce_report.py
```

For a separate offline environment, run `python3 -m venv .venv`, then `.venv/bin/python -m pip install -r requirements-offline.txt` and `.venv/bin/python tools/reproduce_report.py`. For the offline tests, use `PATH="$PWD/.venv/bin:$PATH" bash tools/test.sh`. Keep the virtual environment out of the ROS build shell.

| Output | What to check |
|---|---|
| derived/table1.csv | Six rows. Strict matches are 18/18 on Branch for each policy, 28/36 vs 23/36 on Loop and 25/36 vs 22/36 on Blocked. Times use completed runs. Distance uses all six. |
| derived/runs.csv | 36 unique trials, including budget terminations. The 11 cm column is a post hoc sensitivity check. |
| derived/near_goal.csv | Robot distances at result production and rejection for all four near-goal cases. |
| derived/v03_blocked.csv | Initial valve bypasses, subsequent wall views and matched outcomes. |
| derived/refit_scope.csv | Original and recovered scan metadata, with separate flags for Wu’s initial, combined and independent diagnostic groups. |
| derived/loop_outlier.csv | The single EXIT registration beyond 25 cm. |
| derived/table2.csv | Five switches with arrival attempt and final sign error. Raw identifiers and full precision are retained. |
| derived/interruptions.csv | Four interrupted drives, linked to the physical plate by class and position. |
| derived/figure3.png | Counts per physical plate at the two scoring gates, drawn from boards.csv. |
| derived/search_jobs.csv | Completed replacement searches in the 18 Proposed runs. |
| derived/switches.csv | Navigation records used in Table II. Five requests, four first drives cancelled for a sign candidate, one immediate arrival and three eventual arrivals. |
| derived/wu_summary.json | Combined diagnostic and batch summaries from Wu’s original per-frame outputs. |
| derived/d12_refit.csv | Independent wall fits for the 27 original Blocked registrations, including the five remaining strict errors. |
| derived/freeze.txt | 36 passes and zero warnings after adding the 12 recovered snapshots. Seven frozen runtime SLAM values checked per run. |

The script verifies hashes, runs the freeze checker, independently matches signs at each tolerance and compares results with the archived run and group tables. Re-running replaces the derived files. Use `--out other_directory` for a separate copy. To use the complete archive, pass `--archive /path/to/Robotics_v4_36runs_complete.zip`. Both inputs give the same tables. In either case the script also loads [Ren’s supplement](evidence/notes/D12.md) for the parameter checks and a separate offline diagnostic. The archived manifest and formal scores remain unchanged.

## Run one mission in Gazebo

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. Start with the [ROS Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). If the documentation site does not load, see the [official Jazzy installation source](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst). With the ROS apt sources configured, the main dependencies are

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox \
  ros-jazzy-cv-bridge ros-jazzy-xacro ros-jazzy-rosbag2-storage-mcap \
  python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
  python3-opencv python3-matplotlib xvfb xauth
bash tools/build.sh
bash tools/run.sh branch proposed example_branch_01 81
python3 tools/score_run.py results/example_branch_01
```

The build installs the interfaces, localisation and mission packages in a local colcon overlay. The run script starts the headless simulator, continuous detector, SLAM, Nav2 and mission controller. It records SLAM input, runs motion validation and checks the freeze. Use one mission at a time, a new ID and an unused ROS domain. The budget is 600 simulated seconds after readiness. Allow time for startup and shutdown. The launcher preserves previous runs and refuses duplicate IDs.

Read `results/example_branch_01/summary.json` for termination, inventory and verified stop, `targets.csv` for positions, and `final_map.pgm` for the map. Look under `live_logs/example_branch_01` for harness output, active parameters and images. A freeze pass checks provenance. The mission outcome and positional matches are separate measurements. For a startup failure, retain the logs, check the build, ROS domain and sensor readiness, then retry with a fresh ID. If a config hash differs, check line endings before editing values. Two YAML files retain their original CRLF bytes through .gitattributes.

For six runs per cell in the 3 × 2 design, `bash tools/matrix.sh newbatch 51` runs both policies sequentially for each trial, using domains 51–86. This is a new batch. Allow several hours and space for recordings. The script stops on harness or freeze failure. The original runs had uncontrolled seeds, two batches and two operators. Individual trajectories and timings vary. The original recording order is in the manifest.

## Where the decisions happen

| Stage | Implementation |
|---|---|
| Simulated robot and layouts | The pinned simulation tree in the integration directory contains the models, worlds, camera and laser configuration. |
| Perception | Sheng Lin's continuous detector under a_live_continuous estimates the plate pose from its four corners. |
| Localisation and scoring | Yuxuan Lu's members/yuxuan_lu/localization provides custom wheel odometry, timestamped transforms, the SLAM configuration and offline class/position scoring. |
| Planning and action | Yutian Wu's 03_src/frontiers and 03_src/mission_control select reachable frontiers and schedule sign checks. 03_src/ros/g13_mission sends goals to Nav2, monitors cancellation and verifies stopping. |
| Formal trials | Yuxuan Lu (B) ran twelve Loop and six Branch trials. Zhengpeng Ren (D) ran twelve Blocked and six Branch trials. **Yuxuan Lu consolidated both batches into the complete 36-run archive.** Yutian Wu independently rescored the archive and analysed the laser and route diagnostics. |

The integration directory is `06_experiments/mission_integration_20261124`. It includes the assembled sources for A (18ed6ef), B (60116ee), C (4749fd1) and the auxiliary single-sign detector (6306b80). The original freeze metadata is at 544bde4. Each archived run is checked against the original C source hashes. For new runs, `tools/run.sh` selects the submission source profile. It accounts for path changes in one C test and three maintenance scripts. The offline reproduction command also verifies the 123 teammate files, allowing the five documented probe and guide updates and the original Windows text line endings. The live configuration checks use the exact scenario and SLAM hashes. See the [submission file hashes](05_validation/results/c_freeze_20261203_v4/submission_source_changes.json).

## Evidence and interpretation

`evidence/formal.zip` contains unchanged selected files from Lu's archive, with member hashes in `evidence/files.json`. The complete archive has SHA-256 `61fe69b0d0f6ac997fc97cf8e27470dd59af35a264732e24679c5bcd7d7eecd1`. The compact copy includes all scoring inputs, transitions and navigation logs, plus the event records for switched runs, Blocked runs and near-goal cases, the near-goal adapter logs and available recording metadata. Large image streams and bags remain in the original archive. The excluded startup attempt has its own manifest entry. Its rerun is included.

For each switch, the script joins the request to its TICK, the subsequent cancellation acknowledgement, and the new navigation token. It supplies the same recorded candidate pair and state to both frozen policy functions. This evaluates the immediate choice at selected switch times. Only the Proposed continuation was recorded at those states. A first drive is the first token for the replacement. Eventual arrival requires an uncancelled status 4 for the same goal ID. Local map gain counts newly known 0.1 m probes within 1.5 m of that goal after the first action. It includes cells that could also have become known on the original route.

The main inventory gate is 10 cm. At 25 cm the totals are 79 vs 78. Registrations are 79 each. Each policy had 90 truth opportunities, of which 84 were observable. Blocked has a hidden valve and a separate observable side-wall valve. Successful stopping and full registration are different outcomes. The two Loop switches came from one timeout. The shorter completed-run times cannot be attributed to those switches. The development replay and Wu's laser diagnostic are documented under evidence/notes. The [Wu refit package](evidence/wu/README.md) includes his original script and the confirmation scans and transforms for all 122 Loop and Blocked registrations. The default reproduction command checks the saved results. To rerun the fit, source ROS 2 Jazzy and run `python3 tools/wu_check.py --rerun`. The independent diagnostic on the six original Blocked runs can be repeated from the included scans. Official scores use the original poses.

## Validation performed for this review

```bash
bash tools/test.sh
bash tools/build.sh
ROS_DOMAIN_ID=96 bash tools/test_ros.sh
python3 tools/score_run.py evidence/verification
```

On 5 December 2026 a clean project directory in the existing ROS2-Ubuntu VM built all three packages. The 309 offline tests covered frontiers (68), mission control (138), registration (17), localisation and scoring (77), and the continuous detector (9). The ROS environment also ran 4 pose and 111 adapter tests. All passed. The separate Branch Proposed validation registered three signs, matched all three at 10 cm and stopped at 114.201 simulated seconds. The first packaging check identified two line-ending mismatches. After restoring the frozen bytes, a second fresh build and run passed. Neither validation run enters the 36. Selected outputs are in evidence/verification. The full matrix and package installation on a blank OS were not repeated during this review.

The current offline test entry reads the fixtures directly from the submission tree and runs the nine single-sign detector tests as well, for 318 offline tests in total. The [image index](evidence/notes/image_index.csv) covers all 158 formal registrations. The compact archive includes all 158 formal photographs, including 45 from the original Branch and Blocked batches checked against Ren’s [collection receipt](evidence/notes/D_collection_receipt.csv). Three verification images are stored separately. Run `python3 tools/check_images.py` to check coverage and hashes.

A later check used a fresh export of commit `3e15105` in a new directory on the existing Ubuntu VM. Three ROS packages built, all 115 ROS tests passed and the archived report was regenerated. A separate Branch Proposed mission, `audit_branch_01`, registered all three signs and stopped after 124.2 simulated seconds. All three matched at 10 cm and the submission freeze check passed. This check is outside the 36 formal trials. The handover adds documentation, saved tables and the group declaration to the tested code. The check used the VM’s existing dependencies and covered one live mission.

## AI assistance and submission

ChatGPT and Codex assisted with report drafting, editing and formatting, analysis of archived records, the replay and reproduction scripts, packaging and validation. Codex wrote and ran the independent wall fit on Ren’s recovered scans, compared wall association methods and revised the discussion. This diagnostic is separate from Wu’s analysis. The formal results come from the team's original simulation runs. The [group declaration](report/Group13_AI_Use_Declaration.pdf) describes the tools, purposes and assisted parts for all four members. Codex also reran Wu’s original fit, extracted the inputs for reproducing it and tested the Git handover. Confidential individual contribution reports belong in the separate submission channel.
