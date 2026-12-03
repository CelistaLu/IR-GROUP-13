"""Preflight and passive clock/disk monitoring for one isolated pilot run."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

BATCH = Path(__file__).resolve().parent
W = BATCH.parents[2]
RUNS = BATCH / "runs"
WATCH = BATCH.parent / "motion_review_fix2_20261129/step_watch.py"
SCRIPTS = W / "03_src/ros/g13_mission/scripts"
RESERVE = 256 * 1024**2


def processes():
    for cmdline in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = [os.fsdecode(s) for s in cmdline.read_bytes().split(b"\0") if s]
        except (OSError, PermissionError):
            continue
        if args:
            yield int(cmdline.parent.name), args


def daemon_domain(args):
    if any("ros2cli.daemon.daemonize" in a for a in args) and "--ros-domain-id" in args:
        return args[args.index("--ros-domain-id")+1]
    return None


def close_finished_cli_daemons():
    # CLI parameter dumps create a discovery daemon outside the launch group.
    # Only stop one proven to belong to a completed run of this batch.
    owned = set()
    for monitor in RUNS.glob("*_monitor.json"):
        run_id = json.loads(monitor.read_text())["run_id"]
        cmd = json.loads((RUNS/(run_id+"_preflight.json")).read_text())["command"]
        owned.add(cmd[cmd.index("--domain")+1])
    stopped = []
    for pid, argv in processes():
        domain = daemon_domain(argv)
        if domain in owned:
            command = "source /opt/ros/jazzy/setup.bash && exec ros2 daemon stop"
            subprocess.run(["bash","-c",command], env=dict(os.environ, ROS_DOMAIN_ID=domain,
                           ROS_LOCALHOST_ONLY="1"), check=True, timeout=15)
            stopped.append(dict(pid=pid, domain=domain))
    if stopped:
        deadline = time.monotonic()+5.
        while time.monotonic()<deadline and any(daemon_domain(a) in owned for _,a in processes()):
            time.sleep(.1)
    return stopped


def preflight():
    stopped = close_finished_cli_daemons()
    service = subprocess.run(["systemctl", "is-active", "systemd-timesyncd"],
                             text=True, capture_output=True).stdout.strip()
    time_daemons, robots = [], []
    for pid, args in processes():
        exe = Path(args[0]).name
        names = {Path(arg).name for arg in args[:2]}
        if names & {"systemd-timesyncd", "chronyd", "ntpd", "ntpsec", "openntpd", "phc2sys", "ptp4l"}:
            time_daemons.append([pid, args[:2]])
        if (names & {"gz", "gzserver", "gzclient", "ros2", "_ros2_daemon", "component_container_isolated",
                     "parameter_bridge", "slam_toolbox", "target_mapper", "wheel_odometry", "mission_node",
                     "robot_state_publisher", "sign_detection_node.py", "bt_navigator", "controller_server",
                     "planner_server", "behavior_server", "amcl", "map_server"}
                or daemon_domain(args) is not None or "--ros-args" in args
                or exe.startswith("gz sim") or any(s.startswith("/opt/ros/") and "/lib/nav2_" in s for s in args[:2])):
            robots.append([pid, args[:2]])
    return dict(timesyncd=service, time_daemons=time_daemons, ros_gazebo_processes=robots, closed_batch_cli_daemons=stopped,
                free_bytes=shutil.disk_usage(W).free)


def write(path, data):
    with path.open("x") as f:
        json.dump(data, f, indent=2)
        f.write("\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scene", choices=("branch", "loop"))
    parser.add_argument("strategy", choices=("baseline", "proposed"))
    parser.add_argument("run_id")
    parser.add_argument("domain", type=int, choices=range(0, 233), metavar="DOMAIN")
    args = parser.parse_args()
    if Path(args.run_id).name != args.run_id:
        parser.error("run_id must be a directory name")
    RUNS.mkdir(exist_ok=True)
    folder = RUNS / args.run_id
    if folder.exists() or (W/"results"/args.run_id).exists():
        parser.error("run_id already used")
    before = preflight()
    print(json.dumps(before), flush=True)
    if (before["timesyncd"] != "inactive" or before["time_daemons"] or before["ros_gazebo_processes"]
            or before["free_bytes"] < RESERVE):
        return 2
    clock = RUNS / (args.run_id+"_clock_steps.txt")
    cmd = ["bash", str(SCRIPTS/"live.sh"), "--test", "search", "--motion-validation",
           "--scene", args.scene, "--strategy", args.strategy, "--detector", "continuous",
           "--run-id", args.run_id, "--domain", str(args.domain), "--log-root", str(RUNS)]
    write(RUNS/(args.run_id+"_preflight.json"), dict(before, command=cmd))
    with clock.open("x") as output, (RUNS/(args.run_id+"_console.log")).open("x") as console:
        watcher = subprocess.Popen([sys.executable, "-B", str(WATCH)], stdout=output, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+5
            while "watch started" not in clock.read_text():
                if watcher.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("Clock monitor did not start")
                time.sleep(.05)
            runner = subprocess.Popen(cmd, cwd=W, stdout=console, stderr=subprocess.STDOUT,
                                      env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"))
            reason = None
            while runner.poll() is None:
                if not reason:
                    if "system clock stepped -" in clock.read_text():
                        reason = "clock_step_back"
                    elif watcher.poll() is not None:
                        reason = "clock_monitor_stopped"
                    elif shutil.disk_usage(W).free < RESERVE:
                        reason = "disk_reserve"
                    if reason:
                        print(reason, flush=True)
                if reason:
                    # Only the uniquely identified mission from this run receives shutdown.
                    for pid, argv in processes():
                        if str(folder/"association_trace.jsonl") in argv:
                            os.kill(pid, signal.SIGINT)
                            break
                time.sleep(1)
        finally:
            watcher.terminate()
            watcher.wait()
    images = [p for p in (folder/"images").rglob("*") if p.is_file()]
    log = clock.read_text()
    after = dict(run_id=args.run_id, runner_exit=runner.returncode, stop_reason=reason,
                 clock_steps=log.count("system clock stepped"), clock_backward_steps=log.count("system clock stepped -"),
                 images=len(images), image_bytes=sum(p.stat().st_size for p in images), free_bytes=shutil.disk_usage(W).free)
    write(RUNS/(args.run_id+"_monitor.json"), after)
    print(json.dumps(after), flush=True)
    return 3 if reason or after["clock_backward_steps"] else runner.returncode


if __name__ == "__main__":
    sys.exit(main())
