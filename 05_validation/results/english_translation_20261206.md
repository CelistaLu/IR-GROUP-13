# English translation of the C branch (2026-12-05 and 2026-12-06)

At C's request, every Chinese text in this branch was translated into English, so that the repository contains no Chinese. Meaning, numbers, hashes, run data and code behaviour were not changed. All results remain Gazebo simulation results.

## What changed

- **58 Markdown files** (module READMEs, planning and interface documents, validation reports, freeze notes and the strategy brief) were translated on 2026-12-05. The five `README_CN.md` files were renamed to `README.md` beforehand, with their links updated.
- **8 remaining files** were translated on 2026-12-06: the report generators `tf_comparison_20261126/tools/write_report.py`, `06_experiments/write_blocked_report.py` and `pilot_20261130/render_report.py`; one string value each in `tf_comparison_20261126/tools/analyze.py`, `tools/prepare_inputs.py`, `analysis.json` and `provenance.json`; and `tf_comparison_20261126/message_to_b.txt`. Only text strings changed.
- Check of the generators: `write_report.py` and `render_report.py` regenerate the current English `validation.md` and `pilot_comparison.md` with no differing lines (line endings ignored). `write_blocked_report.py` reproduces every section it generates in `blocked_headless_validation.md`; the sections added to that report by hand later were never produced by the script.

## What did not change

- Code and parameters under `03_src` and `04_config`. The freeze manifests hash source and configuration files only (no Markdown), so `check_c_freeze.py` results are unaffected.
- Formal scores, run logs, maps and other data files.

## Archived snapshots

17 of the translated Markdown files sit inside archived `before/` snapshots (`motion_update_20261129`, `motion_review_fix_20261129`, `motion_review_fix2_20261129`). Only their Markdown was translated; the code files in those snapshots are unchanged. `motion_upload_manifest_20261130.json` records `published_sha256` values for some of these files; those values refer to the Chinese versions listed below (checked: they match).

## SHA-256 of the Chinese originals

The Chinese originals are kept offline by C. The hashes below are of the versions committed at `544bde4`, so earlier manifests can still be matched against them.

| File (current path) | SHA-256 of the Chinese original |
| --- | --- |
| `01_planning/decisions.md` | `b0a8c5cfff702a0a2c30f173a75b4207b5970a23484d59e9528ddbac2e17f36f` |
| `01_planning/state_machine.md` | `51a3f518e2e9f9b59acbbdc2c34a86490202eba6bfb15d6a1a5ea96f9992e6bd` |
| `01_planning/task_checklist.md` | `498ae2502e61f8067a228d9481597db77c7c671d1c13f07133bdda00b7a7a23f` |
| `02_interfaces/interface_contract.md` | `c71279b69cb6dbf9568d8e254ecb66908f72307cb8a06e8530466a8036c1a0bc` |
| `02_interfaces/interface_form_A_B.md` | `97ab9f2446fa5d76e97fe7dd05dbbe55ae6429f514fd9a40e244b258851c6d71` |
| `03_src/frontiers/README.md` | `f447e9e742c5dbb8d69887c20e5744cdb784f105324d643416be65443bbf53a0` |
| `03_src/mission_control/README.md` | `7a4e8d7b1ad3c6cacb06190e5bf998047d2ed7b421f9f5784d31d69f6c1cca56` |
| `03_src/recovery/README.md` | `bcaa7f1a666eb37176a123fa89c19811f90de5f05079a00bb22a2bdd9a980206` |
| `03_src/strategies/README.md` | `da8442c4e4096faa3ff20db3fb31cf200564b7bd903870f922d0f2124d3e31e7` |
| `03_src/target_register/README.md` | `2519178dbc18b71a4d45feafd09bbcc8fdb85999c225fbe0d67a09bee41e24e6` |
| `04_config/TF_FIX_NOTES.md` | `8e62cc421f80806141345aa91154b4b779a9aa70fffbf95ef4153f4753658acb` |
| `04_config/parameter_inventory.md` | `7eb62558670a813d0ce258163bf889e894915688b5591b71e1d41052d6a8e43f` |
| `05_validation/cases/validation_plan.md` | `a73633db82950c374a1d05b3f8fa89b4e69fea91201534c048581f53f00a2630` |
| `05_validation/results/b_d_strategy_brief_20261203/README.md` (was `README_CN.md`) | `aed799b5df3376953aa4a9eeed9a01aa0479a6da23084e49b31e410320ee31fb` |
| `05_validation/results/blocked_headless_validation.md` | `5016ab6c2136bd69728f79cb7f2577c58657fee68d37965f7b8c99a0e5c5724a` |
| `05_validation/results/bounded_cleanup_validation.md` | `a0da0305e9adac98849fdbd7437d536782e2bacfcf8a3861c04c6b43080bbbf3` |
| `05_validation/results/c_freeze_20261203/README.md` (was `README_CN.md`) | `d849acaae1695e7f5791169c7b8f101f7e132c3a2325b7d84709c814e46ff336` |
| `05_validation/results/c_freeze_20261203_v2/README.md` (was `README_CN.md`) | `b7191a1490e73781a5023a0e1351fef315c985a699cce9f8dee3af44fb08da5b` |
| `05_validation/results/c_freeze_20261203_v3/README.md` (was `README_CN.md`) | `cb0d304e8c50295d517352ca559336ed104cd2614d1387d22bd3d72ac43df767` |
| `05_validation/results/c_freeze_20261203_v4/README.md` (was `README_CN.md`) | `bcf8e9dd0b613d69478c98279a2a5aa8fe1e3e2d339171491b56de63ea82d348` |
| `05_validation/results/cleanup_efficiency_validation.md` | `ecaab853822cd67bb680f2ff4f01db495e090a6cc0ecfb1566232b8c415c3ee4` |
| `05_validation/results/cleanup_validation.md` | `cde685a1809f0eaf34f5e9aa846b5961c46b6be6967dfe473e18804e0bc20d7b` |
| `05_validation/results/frontier_validation.md` | `92255515dafd8f78bb102f5cf9d4fc94b2cd74b0ecb77d8ea377bba6406fcf7c` |
| `05_validation/results/motion_review_fix2_20261129/before/03_src/frontiers/README.md` | `f447e9e742c5dbb8d69887c20e5744cdb784f105324d643416be65443bbf53a0` |
| `05_validation/results/motion_review_fix2_20261129/before/03_src/mission_control/README.md` | `1b5eeb2da5c749bc3db0bb48ddca2b8e80a903f491f5ebb2091926f76193fff6` |
| `05_validation/results/motion_review_fix2_20261129/before/03_src/recovery/README.md` | `bcaa7f1a666eb37176a123fa89c19811f90de5f05079a00bb22a2bdd9a980206` |
| `05_validation/results/motion_review_fix2_20261129/before/03_src/strategies/README.md` | `da8442c4e4096faa3ff20db3fb31cf200564b7bd903870f922d0f2124d3e31e7` |
| `05_validation/results/motion_review_fix2_20261129/before/03_src/target_register/README.md` | `2519178dbc18b71a4d45feafd09bbcc8fdb85999c225fbe0d67a09bee41e24e6` |
| `05_validation/results/motion_review_fix2_20261129/validation.md` | `28a32d79a22e622591477271b5ef139192bb69c8e77aca873fdbd477f2ab1471` |
| `05_validation/results/motion_review_fix_20261129/before/03_src/frontiers/README.md` | `f447e9e742c5dbb8d69887c20e5744cdb784f105324d643416be65443bbf53a0` |
| `05_validation/results/motion_review_fix_20261129/before/03_src/mission_control/README.md` | `1b5eeb2da5c749bc3db0bb48ddca2b8e80a903f491f5ebb2091926f76193fff6` |
| `05_validation/results/motion_review_fix_20261129/before/03_src/recovery/README.md` | `bcaa7f1a666eb37176a123fa89c19811f90de5f05079a00bb22a2bdd9a980206` |
| `05_validation/results/motion_review_fix_20261129/before/03_src/strategies/README.md` | `da8442c4e4096faa3ff20db3fb31cf200564b7bd903870f922d0f2124d3e31e7` |
| `05_validation/results/motion_review_fix_20261129/before/03_src/target_register/README.md` | `2519178dbc18b71a4d45feafd09bbcc8fdb85999c225fbe0d67a09bee41e24e6` |
| `05_validation/results/motion_review_fix_20261129/validation.md` | `a2a68ac9576fe38d565e25e6a2cf0c81705032c7f06538964bfecf74084c8c7e` |
| `05_validation/results/motion_update_20261129/before/03_src/frontiers/README.md` | `f447e9e742c5dbb8d69887c20e5744cdb784f105324d643416be65443bbf53a0` |
| `05_validation/results/motion_update_20261129/before/03_src/mission_control/README.md` | `1b5eeb2da5c749bc3db0bb48ddca2b8e80a903f491f5ebb2091926f76193fff6` |
| `05_validation/results/motion_update_20261129/before/03_src/recovery/README.md` | `bcaa7f1a666eb37176a123fa89c19811f90de5f05079a00bb22a2bdd9a980206` |
| `05_validation/results/motion_update_20261129/before/03_src/strategies/README.md` | `da8442c4e4096faa3ff20db3fb31cf200564b7bd903870f922d0f2124d3e31e7` |
| `05_validation/results/motion_update_20261129/before/03_src/target_register/README.md` | `2519178dbc18b71a4d45feafd09bbcc8fdb85999c225fbe0d67a09bee41e24e6` |
| `05_validation/results/motion_update_20261129/before/04_config/TF_FIX_NOTES.md` | `118817be620c180388fca97333ad26032ef710054ed3730a2441b1e8723c4dad` |
| `05_validation/results/motion_update_20261129/before/04_config/parameter_inventory.md` | `7eb62558670a813d0ce258163bf889e894915688b5591b71e1d41052d6a8e43f` |
| `05_validation/results/motion_update_20261129/validation.md` | `973719d86295c7f6aec1d7a59b08fdd9a0e3c1517047437cd9d4f2d4e16ed484` |
| `05_validation/results/pilot_20261130/README.md` | `1b0552762a1b0e2c895bf059945895cf898cf602d58438671ecb443647fb5c9b` |
| `05_validation/results/pilot_20261130/pilot_comparison.md` | `c1589c2da5ca27ed7d2ff98b374f6d304f1afef2b6f7eb811af91c846f1fdb12` |
| `05_validation/results/pilot_20261130/render_report.py` | `91aac7d745c5a48b249b77116fe299f87e0522501f18b70d5a556bcef87a1d91` |
| `05_validation/results/pilot_20261130/review_20261130/README.md` | `df34b60e208b14a365b81ff24e7f3866ad02dae393f5e30854cca60d177e1bf6` |
| `05_validation/results/proposed_20261130/offline_evidence.md` | `82c79c9701adbb1d093e964f7fa454b5a73ae045bc4ff6573defff81a80b1f17` |
| `05_validation/results/result_template.md` | `e87875be58a68f214576d76dfd63ba923530a42cdf0cfa86c81d6cf06c3bb963` |
| `05_validation/results/shared_frontier_validation.md` | `d49702252f885012269c3558e09df38eccd7efa52452cf17865ed7069be1041f` |
| `05_validation/results/target_register_validation.md` | `f4f7ff065ed6426dc24c491fb920286d4a9c4bd676e3d155ac8a896fac5e391d` |
| `05_validation/results/tf_comparison_20261126/analysis.json` | `2da58389ef5af88dc08d9d7c5fb593469408dfb4a687f599557d85981573489c` |
| `05_validation/results/tf_comparison_20261126/conclusions.md` | `b83b0838f78ef6a2e014f9a5ffe4aa382df0815971c20e7b587be82e8a0f9dd2` |
| `05_validation/results/tf_comparison_20261126/message_to_b.txt` | `553eed86da871fda1b71ebc22ff77fc50bc85d61e009b842fd91f292a5955970` |
| `05_validation/results/tf_comparison_20261126/provenance.json` | `1c70fd38d6ce79193e846d8f26cd658320512dda8f6b5adad0a2af8d11979f6e` |
| `05_validation/results/tf_comparison_20261126/tools/analyze.py` | `d8104de5c419f4f791bcd2367b38fd0d936f50c913d6149908a629fb5740877e` |
| `05_validation/results/tf_comparison_20261126/tools/prepare_inputs.py` | `412b597b4fb279ac13f4870083b87e1b74d187cafa8f7ee304b8f64370959bfe` |
| `05_validation/results/tf_comparison_20261126/tools/write_report.py` | `7569f502c23e0338dd9ff7414f02367fce01f55d2ec7b985f7447c551626abf8` |
| `05_validation/results/tf_comparison_20261126/validation.md` | `a4871032b331ca86645060a85e1c6a256d300a3c1577fe06b724875b3d0657be` |
| `05_validation/results/tf_fix_validation.md` | `b1a941bd2fb96f99ad069fcbbbec6ae7e50bb9281d7462c5b9798db1f4cfd90f` |
| `05_validation/results/two_layouts_validation.md` | `434d4aee71c430868548a8ed8d57817e85999dfa4fee229065e890bf2fe71c79` |
| `06_experiments/README.md` | `4382be4e2ec067ffa5a28043ec63685ea229426dc0b81d9334873798186b3cfb` |
| `06_experiments/run_records/run_template.md` | `0fa8014a3c4ad59f0eed1daab50335fea5b50b26871d19ee4df179dccb53e2cc` |
| `06_experiments/write_blocked_report.py` | `a05c642aeae2803774bdc8b9cc2ae457a381425a36cff5d61e8bcf264fa98df2` |
| `07_report/outline.md` | `3b8dc0aef110112062d23b4155dcc57bcf824b1c64baf2f848c3de1f3a23bead` |
| `08_handover/checklist.md` | `d2ff79de9bb19d01fb0e6d541c85fae326e65a12088ea7482c659564ea854f7d` |
