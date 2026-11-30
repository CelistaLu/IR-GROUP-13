from pathlib import Path
from setuptools import setup

# Package the ORIGINAL source directories. No second implementation or sys.path hack.
root = Path(__file__).parent
setup(
    name="g13_mission", version="0.1.0",
    packages=["g13_mission", "g13_mission_logic", "g13_frontiers", "g13_target_register"],
    package_dir={"g13_mission": "g13_mission", "g13_mission_logic": "../../mission_control",
                 "g13_frontiers": "../../frontiers", "g13_target_register": "../../target_register"},
    data_files=[("share/ament_index/resource_index/packages", ["resource/g13_mission"]),
                ("share/g13_mission", ["package.xml"]),
                ("share/g13_mission/launch", ["launch/mission.launch.py"]),
                ("share/g13_mission/config", ["config/mission.yaml"])],
    install_requires=["setuptools"], zip_safe=False,
    maintainer="IR Group 13 member C", maintainer_email="noreply@example.com",
    description="Asynchronous adapter for the shared mission core", license="Proprietary",
    entry_points={"console_scripts": ["mission_node = g13_mission.node:main"]},
)
