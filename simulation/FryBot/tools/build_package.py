#!/usr/bin/env python3
"""FryBot 시연용 Unity 데이터 만들기 (2026-12-15)

입력
  - RViz 장면 kitchen_aha3d_v1 (Blender 씬에서 내보낸 URDF: 주방 + 젯코봇 3대 + 프린트 모델)
  - Pinky URDF (frybot_description xacro) + pinky_stl/ (DAE → 색깔별 STL)
  - 매장 지도 test_map_v07 roadmap.json (노드·테이블·충전소)
  - 팀 동작 파일 (motion_share/motions)
출력: <Unity 프로젝트>/Assets/StreamingAssets/FryBot/
  - meshes/*.bin  (int32 정점 수, int32 삼각형 수, float32 위치·법선, int32 인덱스) Unity 좌표
  - scene.json    (모델 노드 트리, 매장, 동작, 카메라 기준점)

좌표: ROS/Blender (x 앞, y 왼쪽, z 위, 오른손) → Unity (x 오른쪽, y 위, z 앞, 왼손)
      u = (-y, z, x). 회전 R_u = M R M^T, 관절 회전은 AngleAxis(-θ, M·axis)
"""
import ast
import glob
import hashlib
import json
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation as Rot

HOME = os.path.expanduser("~")
TOOLS = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.join(os.path.dirname(TOOLS), "FryBotDemo")
OUT = os.path.join(PROJ, "Assets", "StreamingAssets", "FryBot")
SCENE = os.path.join(os.path.dirname(TOOLS), "inputs", "kitchen_aha3d_v1")
PINKY_URDF = os.path.join(TOOLS, "pinky.urdf")
PINKY_STL = os.path.join(TOOLS, "pinky_stl")
ROADMAP = os.path.join(TOOLS, "roadmap_v07.json")
MOTIONS = os.path.join(os.path.dirname(TOOLS), "inputs", "motions")

M = np.array([[0, -1, 0], [0, 0, 1], [1, 0, 0]], float)      # ROS → Unity

# Blender 씬에서 매장(aha3d 가 대충 만든 전시대·미니 테이블)은 빼고 팀 지도 기준으로 새로 만듦
SKIP_LINKS = re.compile(r"^(enclosure_(back|front|left|right)|mini_(chair|table)_.*)")
# 팀 지도(map) → 장면 world(책상 모서리 기준, URDF world) : x,y 이동만. 매장 바닥 높이 = 전시대 윗면
#   Blender 전시대 안쪽 x 0.523~2.549, y 0.667~1.853 / 장면 world 원점 = Blender (-0.513, 0.597, 0.834)
STORE_SHIFT = 0.115  # 매장 테이블을 주방 방향으로 이동 (m)
MAP_TX, MAP_TY = 0.724 + 0.513 - STORE_SHIFT, 1.071 - 0.597
STORE_Z = 0.902 - 0.834 + 0.002   # 전시대 윗면(0.068)과 겹치면 바닥이 깜박여서 2mm 띄움
# 동작 파일의 로봇 자리(v4 장면) → 이 장면의 로봇
# aha3d URDF 의 aa85·aab4 받침 방향(90°)은 v4 에서 복사된 값. FK로 확인하니 0° 일 때 동작이
# 접시 받침대·뒤집개·사각 받침에 3~5cm 안으로 맞음 (tools/fit_yaw.py, 2026-12-16 사용자 승인)
MOUNT_RPY = {"robot1_mount_joint": "0 0 0", "robot2_mount_joint": "0 0 0"}

MOTION_SET = [
    {"id": "fried_rice", "file": "볶음밥22.json", "label": "볶음밥 (웍 로봇 aab4 + 뒤집개 로봇 aa85)",
     "main": "robot2", "partner": "robot1", "pour_pose": "자세 56"},   # 웍을 기울여 접시에 담는 자세
    {"id": "plate", "file": "접시옮기기1215.json", "label": "접시 옮기기 (aa1f)", "main": "robot3"},
]


def u_vec(v):
    return (M @ np.asarray(v, float)).tolist()


def u_rot(R):
    q = Rot.from_matrix(M @ R @ M.T).as_quat()          # x y z w
    return [float(x) for x in q]


def tf(xyz="0 0 0", rpy="0 0 0"):
    T = np.eye(4)
    T[:3, 3] = [float(x) for x in xyz.split()]
    T[:3, :3] = Rot.from_euler("xyz", [float(x) for x in rpy.split()]).as_matrix()
    return T


def origin_of(el):
    o = el.find("origin") if el is not None else None
    return tf(o.get("xyz", "0 0 0"), o.get("rpy", "0 0 0")) if o is not None else np.eye(4)


# ── 메시 ─────────────────────────────────────────────────────────────
MESH_CACHE = {}


def read_stl(path):
    b = open(path, "rb").read()
    n = int(np.frombuffer(b, "<u4", 1, 80)[0]) if len(b) >= 84 else 0
    if len(b) == 84 + 50 * n:
        rec = np.frombuffer(b, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n, 84)
        return rec["v"].astype(np.float64)
    v = np.array([[float(x) for x in l.split()[1:4]] for l in b.decode(errors="ignore").splitlines()
                  if l.strip().startswith("vertex")])
    return v.reshape(-1, 3, 3)


def write_mesh(tris_ros, key):
    """삼각형(ROS 좌표, n×3×3) → Unity 메시 파일. 35° 넘게 꺾인 모서리는 각지게, 나머지는 부드럽게"""
    T = tris_ros @ M.T                      # Unity 좌표
    T = T[:, [0, 2, 1], :]                  # 손 방향이 바뀌므로 감는 순서 뒤집기
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    fn = np.cross(b - a, c - a)
    area = np.linalg.norm(fn, axis=1, keepdims=True)
    ok = area[:, 0] > 1e-14
    T, fn, area = T[ok], fn[ok], area[ok]
    fnu = fn / area
    P = T.reshape(-1, 3)
    FN = np.repeat(fnu, 3, axis=0)
    W = np.repeat(fn, 3, axis=0)            # 면적 가중
    q = np.round(P / 1e-5).astype(np.int64)
    _, pid = np.unique(q, axis=0, return_inverse=True)
    pid = pid.ravel()
    acc = np.zeros((pid.max() + 1, 3))
    np.add.at(acc, pid, W)
    vn = acc[pid]
    vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
    smooth = (vn * FN).sum(1) > math.cos(math.radians(35))
    N = np.where(smooth[:, None], vn, FN)
    key_rows = np.concatenate([q, np.round(N * 1000).astype(np.int64)], axis=1)
    uniq, first, inv = np.unique(key_rows, axis=0, return_index=True, return_inverse=True)
    V, NN, idx = P[first], N[first], inv.ravel().astype(np.int32)
    name = key + ".bin"
    with open(os.path.join(OUT, "meshes", name), "wb") as f:
        f.write(struct.pack("<ii", len(V), len(idx) // 3))
        f.write(V.astype("<f4").tobytes())
        f.write(NN.astype("<f4").tobytes())
        f.write(idx.astype("<i4").tobytes())
    lo, hi = V.min(0), V.max(0)
    return {"file": name, "tris": int(len(idx) // 3), "min": lo.round(4).tolist(), "max": hi.round(4).tolist()}


def mesh_from_file(path, scale, T_vis):
    """메시 파일 + visual origin + scale → Unity 메시. 같은 파일·같은 변환이면 다시 쓰지 않음"""
    key = hashlib.md5(f"{os.path.relpath(path, os.path.dirname(TOOLS))}|{scale}|{np.round(T_vis, 6).tobytes()}".encode()).hexdigest()[:12]
    if key in MESH_CACHE:
        return MESH_CACHE[key]
    tri = read_stl(path) * np.asarray(scale)
    tri = tri @ T_vis[:3, :3].T + T_vis[:3, 3]
    info = write_mesh(tri, os.path.splitext(os.path.basename(path))[0][:40] + "_" + key)
    MESH_CACHE[key] = info
    return info


def material_of(name, color):
    """이름으로 재질 고르기 (금속·플라스틱)"""
    n = name.lower()
    if re.search(r"wok|burner|basket|spatula(?!_holder)", n):
        return {"metal": 0.6, "smooth": 0.55}
    if re.search(r"joint|g_base|gripper|flange", n):
        return {"metal": 0.1, "smooth": 0.6}
    if re.search(r"plate|slide|stand|holder", n):
        return {"metal": 0.0, "smooth": 0.5}
    return {"metal": 0.0, "smooth": 0.25}


# ── URDF → 노드 트리 ─────────────────────────────────────────────────
def urdf_model(path, mesh_resolver, skip=None, root_name=None, rpy_override=None):
    root = ET.parse(path).getroot()
    for j in root.findall("joint"):                      # 원본 URDF는 그대로 두고 여기서만 방향을 바꿈
        if rpy_override and j.get("name") in rpy_override:
            j.find("origin").set("rpy", rpy_override[j.get("name")])
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    child_of = {j.find("child").get("link"): j for j in joints}
    parents = {j.find("parent").get("link") for j in joints}
    roots = [n for n in links if n not in child_of]
    root_link = root_name or roots[0]
    order, stack = [], [root_link]
    kids = {}
    for j in joints:
        kids.setdefault(j.find("parent").get("link"), []).append(j.find("child").get("link"))
    while stack:
        n = stack.pop()
        if skip and skip.match(n):
            continue
        order.append(n)
        stack.extend(reversed(kids.get(n, [])))
    index = {n: i for i, n in enumerate(order)}
    nodes = []
    mats = {}
    for m in root.iter("material"):
        c = m.find("color")
        if c is not None and m.get("name"):
            mats[m.get("name")] = [float(x) for x in c.get("rgba").split()]
    for n in order:
        j = child_of.get(n)
        node = {"name": n, "parent": -1, "pos": [0, 0, 0], "rot": [0, 0, 0, 1], "joint": None, "visuals": []}
        if j is not None:
            T = origin_of(j)
            node["parent"] = index[j.find("parent").get("link")]
            node["pos"] = u_vec(T[:3, 3])
            node["rot"] = u_rot(T[:3, :3])
            if j.get("type") in ("revolute", "continuous"):
                ax = j.find("axis")
                a = np.array([float(x) for x in (ax.get("xyz") if ax is not None else "1 0 0").split()])
                node["joint"] = {"name": j.get("name"), "axis": u_vec(a)}
        for v in links[n].findall("visual"):
            g = v.find("geometry/mesh")
            if g is None:
                box = v.find("geometry/box")
                if box is None:
                    continue
                sx, sy, sz = [float(x) for x in box.get("size").split()]
                corners = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
                F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
                tri = corners[np.array(F)]
                T_vis = origin_of(v)
                tri = tri @ T_vis[:3, :3].T + T_vis[:3, 3]
                info = write_mesh(tri, f"box_{n}")
            else:
                path_m = mesh_resolver(g.get("filename"))
                if path_m is None:
                    continue
                sc = [float(x) for x in g.get("scale", "1 1 1").split()]
                res = path_m if isinstance(path_m, list) else [(path_m, None)]
                for p, col in res:
                    info = mesh_from_file(p, sc, origin_of(v))
                    c = col or [0.8, 0.8, 0.8, 1]
                    mat = v.find("material")
                    if col is None and mat is not None:
                        cc = mat.find("color")
                        c = [float(x) for x in cc.get("rgba").split()] if cc is not None else mats.get(mat.get("name"), c)
                    node["visuals"].append({"mesh": info["file"], "color": c[:3], **material_of(n, c)})
                continue
            mat = v.find("material")
            cc = mat.find("color") if mat is not None else None
            c = [float(x) for x in cc.get("rgba").split()] if cc is not None else mats.get(mat.get("name") if mat is not None else "", [0.8, 0.8, 0.8, 1])
            node["visuals"].append({"mesh": info["file"], "color": c[:3], **material_of(n, c)})
        nodes.append(node)
    return nodes


# ── 매장 (팀 지도 v07) ───────────────────────────────────────────────
def store_model(rm):
    s = rm["store"] if isinstance(rm["store"], dict) else ast.literal_eval(rm["store"])

    def w(x, y, z=0.0):                      # 지도 좌표 → 장면 world(ROS) → Unity
        return u_vec([x + MAP_TX, y + MAP_TY, z + STORE_Z])

    boxes = []                                # (이름, 중심 ROS, 크기 ROS, 색, 재질)

    def box(name, x0, y0, x1, y1, z0, z1, color, metal=0.0, smooth=0.3):
        boxes.append((name, [(x0 + x1) / 2 + MAP_TX, (y0 + y1) / 2 + MAP_TY, (z0 + z1) / 2 + STORE_Z],
                      [abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)], color, metal, smooth))

    bx0, by0, bx1, by1 = s["bounds"]
    bx1 += 0.040  # H1의 후면 트레이와 충전소 뒤 벽 사이 31 mm 확보
    # 실물 팔의 접시 전달 지점은 유지한다.
    rm["nodes"]["D1_STOP"] = [1.0689 - MAP_TX, 0.6866 - MAP_TY]
    box("store_floor", bx0, by0, bx1, by1, -0.004, 0.0, [0.86, 0.80, 0.70], smooth=0.45)          # 나무 바닥 느낌
    wt, wh = 0.012, 0.16
    door_x = s.get("door", [1.58, -0.2])[0]
    box("wall_back", bx1, by0 - wt, bx1 + wt, by1 + wt, 0, wh, [0.95, 0.95, 0.93])
    box("wall_left", bx0, by1, bx1, by1 + wt, 0, wh, [0.95, 0.95, 0.93])
    box("wall_right_a", bx0, by0 - wt, door_x - 0.12, by0, 0, wh, [0.95, 0.95, 0.93])           # 입구 자리 비움
    box("wall_right_b", door_x + 0.12, by0 - wt, bx1, by0, 0, wh, [0.95, 0.95, 0.93])
    box("pass_counter", bx0 - wt, by0 - wt, bx0, by1 + wt, 0, 0.05, [0.80, 0.80, 0.82], 0.3, 0.6)
    for tid, t in s["tables"].items():
        x0, y0, x1, y1 = t["table"]
        box(f"table{tid}_top", x0, y0, x1, y1, 0.105, 0.115, [0.62, 0.45, 0.30], smooth=0.5)
        for lx, ly in ((x0 + 0.01, y0 + 0.01), (x1 - 0.01, y0 + 0.01), (x0 + 0.01, y1 - 0.01), (x1 - 0.01, y1 - 0.01)):
            box(f"table{tid}_leg", lx - 0.005, ly - 0.005, lx + 0.005, ly + 0.005, 0, 0.105, [0.35, 0.25, 0.18])
        for k, (cx0, cy0, cx1, cy1) in enumerate(t["chairs"]):
            mx, my = (cx0 + cx1) / 2, (cy0 + cy1) / 2
            hw = min(cx1 - cx0, cy1 - cy0) * 0.36
            box(f"table{tid}_chair{k}", mx - hw, my - hw, mx + hw, my + hw, 0.06, 0.07, [0.93, 0.93, 0.93])
            for sx in (-1, 1):
                for sy in (-1, 1):
                    box(f"table{tid}_chairleg", mx + sx * hw * 0.8 - 0.003, my + sy * hw * 0.8 - 0.003,
                        mx + sx * hw * 0.8 + 0.003, my + sy * hw * 0.8 + 0.003, 0, 0.06, [0.5, 0.5, 0.5], 0.5, 0.6)
            # 등받이: 테이블에서 먼 쪽
            tx = (x0 + x1) / 2
            side = -1 if mx < tx else 1
            if abs(mx - tx) > 0.02:
                bx = mx + side * hw
                box(f"table{tid}_chairback", bx - 0.004, my - hw, bx + 0.004, my + hw, 0.07, 0.13, [0.93, 0.93, 0.93])
    for h in rm["homes"] if isinstance(rm["homes"], list) else ast.literal_eval(rm["homes"]):
        x, y = rm["nodes"][h]
        box(f"charger_{h}", x + 0.05, y - 0.06, x + 0.09, y + 0.06, 0, 0.05, [0.2, 0.55, 0.95], 0.2, 0.6)
    nodes = [{"name": "store", "parent": -1, "pos": [0, 0, 0], "rot": [0, 0, 0, 1], "joint": None, "visuals": []}]
    unit = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
    F = np.array([(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)])
    groups = {}
    for name, c, sz, col, metal, sm in boxes:
        tri = (unit * sz + c)[F]
        groups.setdefault((tuple(col), metal, sm), []).append(tri)
    for i, ((col, metal, sm), tris) in enumerate(groups.items()):
        info = write_mesh(np.concatenate(tris), f"store_{i}")
        nodes[0]["visuals"].append({"mesh": info["file"], "color": list(col), "metal": metal, "smooth": sm})
    # 노드·테이블 위치 (Unity)
    node_u = {k: w(x, y) for k, (x, y) in rm["nodes"].items()}
    tables_u = {tid: w((t["table"][0] + t["table"][2]) / 2, (t["table"][1] + t["table"][3]) / 2, 0.115) for tid, t in s["tables"].items()}
    st = rm["stations"] if isinstance(rm["stations"], dict) else ast.literal_eval(rm["stations"])
    docks = rm["docks"] if isinstance(rm["docks"], dict) else ast.literal_eval(rm["docks"])
    return nodes, {"nodes": node_u, "edges": rm["edges"], "tables": tables_u, "stations": st,
                   "docks": {k: v["yaw_deg"] for k, v in docks.items()},
                   "homes": ast.literal_eval(rm["homes"]) if isinstance(rm["homes"], str) else rm["homes"],
                   "floor_y": u_vec([0, 0, STORE_Z])[1]}


# ── 동작 ─────────────────────────────────────────────────────────────
def load_motion(cfg):
    m = json.load(open(os.path.join(MOTIONS, cfg["file"]), encoding="utf-8"))

    def pts(p):
        out = []
        for x in p:
            t = x["time_from_start"]
            t = t["sec"] + t["nanosec"] * 1e-9 if isinstance(t, dict) else float(t)
            out.append([t] + x["positions"])
        return out

    tracks = {cfg["main"]: pts(m["points"])}
    if cfg.get("partner") and m.get("partner"):
        tracks[cfg["partner"]] = pts(m["partner"]["points"])
    grip = {}
    if m.get("gripper"):
        grip[cfg["main"]] = m["gripper"]
    if cfg.get("partner") and m.get("partner", {}).get("gripper"):
        grip[cfg["partner"]] = m["partner"]["gripper"]
    dur = max(v[-1][0] for v in tracks.values())
    events = []
    if cfg.get("pour_pose"):                      # 그 자세에 가장 가까운 시각 = 볶음밥이 접시로 옮겨지는 때
        st = next(x for x in m["pose_steps"] if x.get("name") == cfg["pour_pose"])
        goal = np.radians(st["angles"])
        tr = np.array(tracks[cfg["main"]])
        k = int(np.argmin(np.linalg.norm(tr[:, 1:] - goal, axis=1)))
        events.append({"t": float(tr[k, 0]), "type": "pour", "robot": cfg["main"]})
    return {"id": cfg["id"], "label": cfg["label"], "duration": dur, "tracks": tracks, "gripper": grip, "events": events,
            "joints": ["joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3", "joint5_to_joint4",
                       "joint6_to_joint5", "joint6output_to_joint6"]}


def main():
    os.makedirs(os.path.join(OUT, "meshes"), exist_ok=True)
    for f in glob.glob(os.path.join(OUT, "meshes", "*.bin")):
        os.remove(f)
    sdir = SCENE

    def res_scene(fn):
        return os.path.join(sdir, fn) if not fn.startswith("file://") else fn[7:]

    kitchen = urdf_model(os.path.join(sdir, "scene.urdf"), res_scene, skip=SKIP_LINKS, root_name="world",
                         rpy_override=MOUNT_RPY)
    pcol = json.load(open(os.path.join(PINKY_STL, "colors.json")))

    def res_pinky(fn):
        if fn.endswith(".stl") and "/collision/" in fn:
            return None
        base = os.path.splitext(os.path.basename(fn))[0]
        return [(os.path.join(PINKY_STL, p["file"]), p["color"] + [1]) for p in pcol.get(base, [])]

    pinky = urdf_model(PINKY_URDF, res_pinky, root_name="base_footprint")
    rm = json.load(open(ROADMAP))
    store_nodes, store = store_model(rm)
    info = json.load(open(os.path.join(sdir, "scene.json"), encoding="utf-8"))
    motions = [load_motion(c) for c in MOTION_SET]
    out = {
        "made": "tools/build_package.py", "units": "m, Unity 좌표",
        "models": {"kitchen": kitchen, "store": store_nodes, "pinky": pinky},
        "robots": {m: {"label": info["robots"][m], "joints": info["joints"][m], "home": info["blender_pose_rad"][m]} for m in info["mounts"]},
        "store": store, "motions": motions,
    }
    # 시작 전에도 각 팔은 녹화된 첫 자세를 유지한다.
    for motion in motions:
        for rid, track in motion["tracks"].items():
            out["robots"][rid]["home"] = track[0][1:]
    json.dump(out, open(os.path.join(OUT, "scene.json"), "w", encoding="utf-8"), ensure_ascii=False)
    n = len(glob.glob(os.path.join(OUT, "meshes", "*.bin")))
    size = sum(os.path.getsize(f) for f in glob.glob(os.path.join(OUT, "meshes", "*.bin"))) / 1e6
    print(f"노드: 주방 {len(kitchen)} · 매장 {len(store_nodes)} · Pinky {len(pinky)} / 메시 {n}개 {size:.1f}MB / 동작 {[m['id'] for m in motions]}")


if __name__ == "__main__":
    main()
