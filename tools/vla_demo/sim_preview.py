"""Publish one non-actuating preview on FryBot SIM 74 and verify delivery."""
import json
import os
import sys
import time
from urllib.request import urlopen
from decide import decide

TOPIC = "/frybot_demo/vla/preview"


def validate(packet):
    expected = decide(packet["observation"])
    if expected != packet["decision"]:
        raise ValueError("inconsistent decision")
    return expected


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "74":
        raise SystemExit("Only ROS_DOMAIN_ID=74 allowed")
    result = validate(json.load(sys.stdin))
    from std_msgs.msg import String
    import rclpy
    rclpy.init(args=[])
    nodes = []
    try:
        if rclpy.get_default_context().get_domain_id() != 74:
            raise RuntimeError("domain mismatch")
        for name in ("preview_source", "preview_viewer"):
            nodes.append(rclpy.create_node("frybot_vla_" + name, enable_rosout=False,
                                           start_parameter_services=False))
        src, viewer = nodes
        seen, received = {}, []
        viewer.create_subscription(String, "/frybot/state",
                                   lambda msg: seen.update(run=json.loads(msg.data).get("run_id")), 10)
        viewer.create_subscription(String, "/sim/world_state",
                                   lambda msg: seen.update(world=bool(json.loads(msg.data))), 10)
        viewer.create_subscription(String, TOPIC, lambda msg: received.append(msg.data), 10)
        pub = src.create_publisher(String, TOPIC, 10)
        until = time.monotonic() + 15
        while time.monotonic() < until:
            rclpy.spin_once(viewer, timeout_sec=0.1)
            if (seen.get("world") and seen.get("run") and pub.get_subscription_count()
                    and all(viewer.count_publishers(t) == 1 for t in
                            ["/frybot/state", "/sim/world_state", TOPIC])):
                break
        else:
            raise RuntimeError("unique, active SIM and viewer required")
        with urlopen("http://127.0.0.1:8080/api/state", timeout=3) as response:
            state = json.load(response)
        if not state["world"] or state["rest"]["run_id"] != seen["run"]:
            raise RuntimeError("SIM run mismatch")
        value = json.dumps(dict(run_id=seen["run"], **result))
        pub.publish(String(data=value))
        until = time.monotonic() + 3
        while value not in received and time.monotonic() < until:
            rclpy.spin_once(viewer, timeout_sec=0.1)
        if value not in received:
            raise RuntimeError("preview not received")
        print("SIM_RECEIVED", TOPIC, value)
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
