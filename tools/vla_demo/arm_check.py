"""JetCobot interface audit. No ActionClient, command publisher, or execution path."""
import argparse
import json
import math
from pathlib import Path
import time

ARMS = ("cook_arm_a", "cook_arm_b")
MASTER = "/frybot_arm/arm_job"
TYPE = "frybot_interfaces/action/ArmJob"


def check_sample(status, joints, names, base, tolerance, age):
    if not math.isfinite(age) or not 0 <= age < 3:
        return "stale"
    if status.state != "IDLE" or status.job or status.task_id or status.error:
        return "busy_or_fault"
    if (list(joints.name) != list(names) or len(names) != 6 or
            len(joints.position) != 6 or len(base) != 6):
        return "joint_layout"
    if not 0 < tolerance <= 3:
        return "bad_tolerance"
    if not all(abs(math.degrees(q) - b) < tolerance for q, b in zip(joints.position, base)):
        return "off_base"
    return "observed_idle_at_base"


def jet_profile(poses, calibration):
    a = poses["arms"]["cook_arm_a"]
    if (a["motion_robot"] != "jetcobot_aa85" or a["gripper"] is not True
            or len(a["base"]) != 6 or calibration["arm"] != "cook_arm_a"
            or not calibration.get("plate") or not calibration.get("intrinsics")):
        raise ValueError("JetCobot aa85 mapping or plate calibration missing")
    return dict(model=a["motion_robot"], joints=6, unit="rad",
                gripper_feedback="not_in_joint_states",
                calibration="file_present_not_field_verified")


def inspect_contract(config):
    from rclpy.serialization import serialize_message, deserialize_message
    from frybot_interfaces.action import ArmJob
    from frybot_arm import MASTER_ACTION, tool_motion
    if MASTER_ACTION != MASTER:
        raise RuntimeError("unexpected master endpoint")
    motions = tool_motion.load_config(str(config / "cell_motions.yaml"))
    steps = {}
    for job in ("PICK_PLATE", "PLACE_PLATE"):
        motion = motions[job]
        if {step[0] for step in motion["steps"]} != {"cook_arm_a"}:
            raise ValueError("check cell configuration")
        steps[job] = len(motion["steps"])
        # Serialization only. No ROS context or transport is created.
        goal = ArmJob.Goal(task_id="offline_fixture", arm_id="cook_cell",
                           job=job, duration=0.0, params_json="{}")
        for sample in (goal, ArmJob.Feedback(phase="fixture", progress=0.5),
                       ArmJob.Result(success=False, reason="NOT_EXECUTED")):
            if deserialize_message(serialize_message(sample), type(sample)) != sample:
                raise RuntimeError("ROS message mismatch")
    return steps


def observe(config, domain):
    import rclpy
    import yaml
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    from sensor_msgs.msg import JointState
    from frybot_interfaces.msg import ArmStatus
    from frybot_arm.arm_motion import JOINTS
    poses = yaml.safe_load((config / "cook_arm_poses.yaml").read_text())
    samples, sources = {}, {}
    rclpy.init(args=[], domain_id=domain)
    node = rclpy.create_node("vla_arm_observer", enable_rosout=False,
                             start_parameter_services=False)
    try:
        def remember(key, msg):
            samples[key] = (time.monotonic(), msg)

        def status(msg):
            if msg.arm_id in ARMS:
                remember((msg.arm_id, "status"), msg)

        def listener(arm):
            return lambda msg: remember((arm, "joints"), msg)

        node.create_subscription(ArmStatus, "/fleet/arm_status", status, 10)
        for arm in ARMS:
            node.create_subscription(JointState, f"/{arm}/joint_states", listener(arm), 10)
        end = time.monotonic() + 6
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        masters = 0
        for name, namespace in node.get_node_names_and_namespaces():
            if name == "master_controller":
                for path, types in get_action_server_names_and_types_by_node(node, name, namespace):
                    if path == MASTER and TYPE in types:
                        masters += 1
        for arm in ARMS:
            s, j = samples.get((arm, "status")), samples.get((arm, "joints"))
            if not s or not j or node.count_publishers(f"/{arm}/joint_states") != 1:
                sources[arm] = "missing_or_ambiguous"
                continue
            sources[arm] = check_sample(s[1], j[1], JOINTS, poses["arms"][arm]["base"],
                                        float(poses["tolerance_deg"]), time.monotonic()-min(s[0],j[0]))
        return {"domain": domain, "masters": masters, "samples": sources}
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path)
    parser.add_argument("--observe", type=int, choices=[73, 74, 99])
    args = parser.parse_args()
    if args.config is None:
        from ament_index_python.packages import get_package_share_directory
        args.config = Path(get_package_share_directory("frybot_arm")) / "config"
    from importlib.resources import files
    import yaml
    calib = files("frybot_arm").joinpath("arm_data/cook_arm_a/calib.json")
    profile = jet_profile(yaml.safe_load((args.config / "cook_arm_poses.yaml").read_text()),
                          json.loads(calib.read_text()))
    report = {"jetcobot": profile, "execution": "DISABLED", "endpoint": MASTER, "type": TYPE,
              "steps": inspect_contract(args.config)}
    if args.observe:
        report["telemetry"] = observe(args.config, args.observe)
    print(json.dumps(report))
