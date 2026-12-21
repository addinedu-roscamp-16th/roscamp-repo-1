from pathlib import Path
BASE = Path(__file__).resolve().parent.parent
# Unity 방식(로컬 위치·회전 + AngleAxis(-θ, axis))으로 FK → ROS FK 결과를 Unity 로 바꾼 값과 비교
import json, numpy as np, sys
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, ".")
d = json.load(open(BASE / "FryBotDemo/Assets/StreamingAssets/FryBot/scene.json"))
nodes = d["models"]["kitchen"]
q = {}
for m, r in d["robots"].items():
    for j, a in zip(r["joints"], r["home"]): q[j] = a
W = []
for n in nodes:
    Rl = R.from_quat(n["rot"]); p = np.array(n["pos"])
    if n["joint"]:
        Rl = Rl * R.from_rotvec(np.array(n["joint"]["axis"]) / np.linalg.norm(n["joint"]["axis"]) * -q.get(n["joint"]["name"], 0))
    if n["parent"] < 0: W.append((Rl, p))
    else:
        Rp, pp = W[n["parent"]]; W.append((Rp * Rl, pp + Rp.apply(p)))
name = {n["name"]: i for i, n in enumerate(nodes)}
M = np.array([[0, -1, 0], [0, 0, 1], [1, 0, 0]])
# ROS FK (scene.urdf) 기준값
import xml.etree.ElementTree as ET
root = ET.parse(BASE / "inputs/kitchen_aha3d_v1/scene.urdf").getroot()
if "--raw" not in sys.argv:
    from build_package import MOUNT_RPY
    for joint in root.findall("joint"):
        if joint.get("name") in MOUNT_RPY:
            joint.find("origin").set("rpy", MOUNT_RPY[joint.get("name")])
def T(o):
    X = np.eye(4)
    if o is None: return X
    X[:3, 3] = [float(x) for x in o.get("xyz", "0 0 0").split()]; X[:3, :3] = R.from_euler("xyz", [float(x) for x in o.get("rpy", "0 0 0").split()]).as_matrix(); return X
ch = {}
for j in root.findall("joint"): ch.setdefault(j.find("parent").get("link"), []).append(j)
F = {"world": np.eye(4)}; st = ["world"]
while st:
    p = st.pop()
    for j in ch.get(p, []):
        X = F[p] @ T(j.find("origin"))
        if j.get("type") == "revolute":
            Z = np.eye(4); Z[:3, :3] = R.from_rotvec(np.array([float(x) for x in j.find("axis").get("xyz").split()]) * q.get(j.get("name"), 0)).as_matrix(); X = X @ Z
        F[j.find("child").get("link")] = X; st.append(j.find("child").get("link"))
worst = 0
for k in ["robot1_gripper", "robot2_joint6_flange", "wok", "robot3_gripper", "burner", "spatula", "slide1"]:
    pu = W[name[k]][1]; pr = M @ F[k][:3, 3]
    Ru = W[name[k]][0].as_matrix(); Rr = M @ F[k][:3, :3] @ M.T
    e = np.linalg.norm(pu - pr); er = np.abs(Ru - Rr).max(); worst = max(worst, e)
    print(f"{k:22s} 위치 차 {e*1000:.3f}mm  회전 차 {er:.2e}")
print("최대", worst * 1000, "mm")
