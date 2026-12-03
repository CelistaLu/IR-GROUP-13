"""Verify the frozen inputs and distinguish timed mission events from launch teardown."""
from hashlib import sha256
import json
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent
W = HERE.parents[2]
INTEGRATION = W/"06_experiments/mission_integration_20261124"
I = INTEGRATION/"members/yuxuan_lu/localization"


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def verify_switches(metric, result, params):
    proposed = metric.get("proposed")
    if not proposed:
        return []
    def rows(name):
        return [json.loads(line) for line in (result/(name+".jsonl")).read_bytes().splitlines()]
    transitions, adapter, nav = rows("transitions"), rows("adapter"), rows("nav_goals")
    requests = {a["nav_token"]:a for a in adapter if a["event"]=="proposed_switch_requested"}
    applied = [r for r in transitions if r["reason"]=="strategy_switch_applied"]
    assert len(requests)==proposed["goal_switch_requests"]
    assert len(applied)==len(proposed["switches"])==proposed["effective_goal_switches"]
    assert len(applied)<=params["proposed.max_switches"]
    start = {a["token"]:r["at"] for r in transitions for a in r["actions"] if a["kind"]=="SEND_NAV"}
    histories = []
    for s in proposed["switches"]:
        old = s["old_nav_token"]
        request=requests[old]
        age=request["at"]-request["produced_at"]
        hold=request["at"]-start[old]
        assert hold>=params["core.minimum_hold_s"] and 0<=age<=params["proposed.result_ttl_s"]
        assert request["old_goal"]["data"]["kind"]==request["new_goal"]["data"]["kind"]=="frontier"
        assert 0<=s["current_gain_m2"]<params["proposed.threshold_m2"]<=s["expected_gain_m2"]
        assert s["robot_to_old_at_request_m"]>=params["proposed.min_goal_distance_m"]
        assert s["new_to_old_m"]>=params["frontier.visit_radius"]
        assert 0<=s["used_map_lag"]<=params["proposed.max_map_lag"]
        tr,=[r for r in applied if r["at"]==s["at"]]
        new,=[a for a in tr["actions"] if a["kind"]=="SEND_NAV"]
        assert tr["event"]=="CANCEL_ACK" and new["token"]!=old and new["data"]["goal"]["goal_id"]==s["new_id"]
        assert not any(n["event"]=="viewpoint_observed" and n.get("token")==old for n in nav)
        finishes=[{k:n[k] for k in ("at","token","status","error","cancel_requested")} for n in nav
                  if n["event"]=="finished" and n.get("kind")=="nav" and n.get("goal",{}).get("goal_id")==s["new_id"]]
        histories.append(dict(old_token=old,new_token=new["token"],held_before_request_s=hold,
                              result_age_at_request_s=age,snapshot_lag=s["used_map_lag"],navigation_results=finishes))
    return histories


def main():
    pre = read(HERE/"source_preflight.json")
    for k, v in pre["original_manifests"].items():
        assert sha(INTEGRATION/k) == v, k
    for k, v in pre["local_B_hashes"].items():
        assert sha(I/k) == v, k
    a = read(HERE/"a_live_continuous_sha256.json")
    for k, v in a["files"].items():
        assert sha(INTEGRATION/"a_live_continuous"/k) == v, k
    runtime, common, domains = {}, {}, set()
    for m in sorted((HERE/"metrics").glob("*.json")):
        run = m.stem
        logs = HERE/"runs"/run
        context = read(logs/"test_context.json")
        assert context["domain"] not in domains and 0 <= context["domain"] <= 232
        domains.add(context["domain"])
        assert context["detector_revision"]=="ea4a210" and context["allow_class_only_detections"] is True
        assert context["association_mode"]=="class_position" and context["runtime_truth"] is False
        check = read(HERE/"runs"/(run+"_preflight.json"))
        assert check["timesyncd"]=="inactive" and not check["time_daemons"] and not check["ros_gazebo_processes"]
        result = W/"results"/run
        params = read(result/"run_context.json")["parameters"] if (result/"run_context.json").exists() else None
        if params:
            assert params["core.mission_budget_s"]==600 and params["wall.enabled"] and params["core.minimum_hold_s"]==5
            if params["strategy"] == "proposed":
                expected = {"threshold_m2":.25, "min_goal_distance_m":2., "result_ttl_s":3.,
                            "max_map_lag":3, "retry_interval_s":5., "max_switches":3}
                assert all(params["proposed."+k]==v for k,v in expected.items())
            shared = {k:v for k,v in params.items() if not k.startswith("proposed.")
                      and k not in {"run_id","strategy","scene"}}
            if not common:
                common = shared
            assert common == shared, run
        shutdown = False
        died = {"during_launch_or_mission":[], "after_shutdown_requested":[]}
        for line in (logs/"launch.log").read_text(errors="replace").splitlines():
            if "user interrupted with ctrl-c" in line or "sending signal 'SIGINT'" in line:
                shutdown=True
            match = re.search(r"\[ERROR\] \[([^\]]+)\]: process has died \[pid \d+, exit code (-?\d+)",line)
            if match:
                died["after_shutdown_requested" if shutdown else "during_launch_or_mission"].append(
                    {"process":match.group(1),"exit_code":int(match.group(2))})
        runtime[run]=dict(domain=context["domain"], shared_parameter_check=params is not None,
                          launch_process_exit_errors=died,
                          effective_switch_checks=verify_switches(read(m),result,params) if params else None)
    doc=dict(source_hashes_still_match=True, common_mission_parameters=common, run_checks=runtime)
    (HERE/"batch_audit.json").write_bytes((json.dumps(doc,indent=2)+"\n").encode())


if __name__ == "__main__":
    main()
