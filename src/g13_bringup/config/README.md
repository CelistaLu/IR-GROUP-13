# Configuration ownership

`mission.example.json` is a planning template, not a ROS parameter file. The team
must choose actual values in pilots and add the loader/ROS YAML when implementing
the mission. A owns perception/Nav2, B geometry/TF, C mission/reassessment, D run manifests.
All nulls are intentional unresolved choices. Do not convert them silently to zero.
One target is for the MVP; use three unique IDs for core trials.
Store offline position tolerances and ground-truth paths separately under evaluation.
Do not give runtime nodes true target positions or a prebuilt environment map.
