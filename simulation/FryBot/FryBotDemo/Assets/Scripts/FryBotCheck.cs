// 겹침 검사 (-frybotCheck [몇 프레임마다]): 시연을 그대로 재생하며 움직이는 부품의 삼각형 면이
// 다른 부품을 뚫는 프레임과 깊이를 로그에 남긴다. 화면은 저장하지 않는다. 평소 재생에는 영향 없음.
using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    public static class FryBotCheck
    {
        class Node { public Bounds b; public int from, count, left = -1, right = -1; }
        class Tree
        {
            public Vector3[] v; public int[] t; public int[] order; public readonly List<Node> nodes = new List<Node>();
            public Tree(Mesh mesh)
            {
                v = mesh.vertices; t = mesh.triangles; order = new int[t.Length / 3];
                var center = new Vector3[order.Length];
                for (int i = 0; i < order.Length; i++) { order[i] = i; center[i] = (v[t[3 * i]] + v[t[3 * i + 1]] + v[t[3 * i + 2]]) / 3; }
                Split(0, order.Length, center);
            }
            int Split(int from, int count, Vector3[] center)
            {
                var n = new Node { from = from, count = count };
                n.b = new Bounds(v[t[3 * order[from]]], Vector3.zero);
                for (int i = from; i < from + count; i++)
                    for (int k = 0; k < 3; k++) n.b.Encapsulate(v[t[3 * order[i] + k]]);
                int id = nodes.Count; nodes.Add(n);
                if (count > 8)
                {
                    var s = n.b.size;
                    int axis = s.x > s.y && s.x > s.z ? 0 : s.y > s.z ? 1 : 2;
                    System.Array.Sort(order, from, count, Comparer<int>.Create((a, b) => center[a][axis].CompareTo(center[b][axis])));
                    n.left = Split(from, count / 2, center);
                    n.right = Split(from + count / 2, count - count / 2, center);
                }
                return id;
            }
        }

        class Part { public MeshFilter mf; public Renderer r; public string owner, robot; public int link; public bool mobile; }
        class Hit { public int first, last, count, at; public float depth; public bool baseline; }

        static readonly Dictionary<Mesh, Tree> trees = new Dictionary<Mesh, Tree>();
        static readonly Dictionary<Mesh, Vector3> treeSize = new Dictionary<Mesh, Vector3>();
        static readonly Dictionary<(int, int), (Matrix4x4 m, float depth)> cache = new Dictionary<(int, int), (Matrix4x4, float)>();
        static readonly Dictionary<string, Hit> hits = new Dictionary<string, Hit>();
        static List<Part> parts;
        static int partsAt = -1000;
        static bool first = true;

        static void Collect()
        {
            parts = new List<Part>();
            foreach (var mf in Object.FindObjectsByType<MeshFilter>(FindObjectsSortMode.None))
            {
                var r = mf.GetComponent<Renderer>();
                if (r == null || mf.sharedMesh == null) continue;
                var p = new Part { mf = mf, r = r, link = -1 };
                string owner = null, skip = null;
                for (var t = mf.transform; t != null && owner == null; t = t.parent)
                {
                    var n = t.name;
                    if (n.StartsWith("Fried rice") || n.StartsWith("fried chicken") || n == "LCD" || n.StartsWith("marker") || n == "Lab Floor"
                        || n.ToLowerInvariant().Contains("rice")) { skip = n; break; }
                    if (n == FryBotWristCam.NodeName) { p.robot = t.parent.name.Split('_')[0]; owner = p.robot + "_cam"; p.link = 7; }
                    else if (n.StartsWith("plate_slot") || n == "basket" || n == "spatula" || n == "wok") { owner = n; p.mobile = true; }
                    else if (n.StartsWith("Pinky_H")) { owner = n; p.mobile = true; }
                    else if (n == "Guest") { owner = "Guest" + t.GetHashCode(); p.mobile = true; }
                    else if (n.StartsWith("robot") && n.Contains("_") && !n.Contains("mount"))
                    {
                        owner = n; p.robot = n.Substring(0, 6);
                        var tail = n.Substring(7);
                        p.link = tail == "g_base" ? 0 : tail == "gripper" ? 7 : tail == "joint6_flange" ? 6
                               : tail.StartsWith("joint") ? tail[5] - '0' : -1;
                    }
                }
                if (skip != null) continue;
                if (owner == null)
                {
                    var mesh = mf.sharedMesh.name;
                    owner = mesh.StartsWith("store_") ? "store:" + mesh.Split('.')[0]
                        : mf.name == "mesh" && mf.transform.parent != null ? mf.transform.parent.name : mf.name;
                    if (owner == "mesh") owner = mesh;
                }
                if (owner.Contains("lamp")) continue;
                p.owner = owner;
                if (p.robot != null && p.link >= 1) p.mobile = true;
                parts.Add(p);
            }
        }

        static bool Skip(Part a, Part b)
        {
            if (a.owner == b.owner || !a.mobile && !b.mobile) return true;
            if (a.owner.EndsWith("_cam") || b.owner.EndsWith("_cam")) return true;   // 카메라는 -frybotCamShots 가 따로 검사
            if (a.robot != null && a.robot == b.robot && a.link >= 0 && b.link >= 0)
            {
                if (Mathf.Abs(a.link - b.link) <= 1) return true;
                if (a.owner.EndsWith("_cam") && b.link >= 6 || b.owner.EndsWith("_cam") && a.link >= 6) return true;
            }
            return false;
        }

        static Tree Get(Mesh mesh)
        {
            var size = mesh.bounds.size;
            if (!trees.TryGetValue(mesh, out var tree) || treeSize[mesh] != size) { trees[mesh] = tree = new Tree(mesh); treeSize[mesh] = size; }
            return tree;
        }

        public static void Run(int frame, string label = "")
        {
            if (parts == null || frame - partsAt >= 30) { Collect(); partsAt = frame; }
            var boxes = new Bounds[parts.Count];
            var on = new bool[parts.Count];
            for (int i = 0; i < parts.Count; i++)
            {
                var p = parts[i];
                on[i] = p.mf != null && p.mf.gameObject.activeInHierarchy && p.r.bounds.center.y > -1f;
                if (on[i]) boxes[i] = p.r.bounds;
            }
            var now = new Dictionary<string, float>();
            for (int i = 0; i < parts.Count; i++)
            {
                if (!on[i]) continue;
                for (int j = i + 1; j < parts.Count; j++)
                {
                    if (!on[j] || !boxes[i].Intersects(boxes[j]) || Skip(parts[i], parts[j])) continue;
                    Part a = parts[i], b = parts[j];
                    // 작은 쪽을 A 로: 큰 쪽 좌표로 옮겨 검사
                    if (boxes[i].size.sqrMagnitude > boxes[j].size.sqrMagnitude) { var s = a; a = b; b = s; }
                    var m = b.mf.transform.worldToLocalMatrix * a.mf.transform.localToWorldMatrix;
                    var key = (a.mf.GetHashCode(), b.mf.GetHashCode());
                    float depth;
                    if (cache.TryGetValue(key, out var c) && Same(c.m, m)) depth = c.depth;
                    else
                    {
                        depth = Depth(Get(a.mf.sharedMesh), Get(b.mf.sharedMesh), m, b.mf.transform.lossyScale.x);
                        cache[key] = (m, depth);
                    }
                    if (depth < .001f) continue;
                    var pair = string.CompareOrdinal(a.owner, b.owner) < 0 ? a.owner + " x " + b.owner : b.owner + " x " + a.owner;
                    if (!now.TryGetValue(pair, out var old) || depth > old) now[pair] = depth;
                }
            }
            foreach (var kv in now)
            {
                if (!hits.TryGetValue(kv.Key, out var h))
                {
                    hits[kv.Key] = h = new Hit { first = frame, baseline = first };
                    Debug.Log($"HIT first frame {frame} {label}: {kv.Key} depth {kv.Value * 1000f:F1} mm");
                }
                h.last = frame; h.count++;
                if (kv.Value > h.depth) { h.depth = kv.Value; h.at = frame; }
            }
            first = false;
            Sight(frame);
        }

        // 손목 카메라의 시야: 렌즈 축과 '집는 점' 사이 각도, 카메라 높이(+Y), 그 사이를 가리는 부품.
        // 그리퍼가 무언가를 쥐고 있을 때만 잰다.
        class View { public int n, blocked, below; public float worstAngle, lowest = 1e9f; public readonly Dictionary<string, int[]> by = new Dictionary<string, int[]>(); }
        static readonly Dictionary<string, View> views = new Dictionary<string, View>();
        static void Sight(int frame)
        {
            foreach (var id in FryBotWristCam.Robots)
            {
                Transform cam = null, grip = null;
                foreach (var p in parts) if (p.mf != null && p.owner == id + "_gripper") { grip = p.mf.transform.parent; break; }
                if (grip == null) continue;
                cam = grip.Find(FryBotWristCam.NodeName);
                Transform held = null;
                foreach (Transform c in grip) if (c.name != "mesh" && c != cam) held = c;
                if (held == null) continue;
                var glass = cam.Find("head/lensGlass");
                var eye = glass.TransformPoint(glass.GetComponent<MeshFilter>().sharedMesh.bounds.center);
                var work = grip.TransformPoint(new Vector3(-.008f, .098f, 0));
                if (!views.TryGetValue(id + " " + held.name, out var v)) views[id + " " + held.name] = v = new View();
                v.n++;
                v.worstAngle = Mathf.Max(v.worstAngle, Vector3.Angle(glass.parent.forward, work - eye));
                float over = eye.y - work.y;
                v.lowest = Mathf.Min(v.lowest, over);
                if (over < 0) v.below++;
                var dir = work - eye; float len = dir.magnitude - .014f;   // 집는 점 바로 앞 14 mm 는 대상 자체
                foreach (var p in parts)
                {
                    if (p.mf == null || !p.mf.gameObject.activeInHierarchy || p.owner == id + "_cam" || p.mf.transform.IsChildOf(held)) continue;
                    var ray = new Ray(eye, dir);
                    if (!p.r.bounds.IntersectRay(ray, out float near) || near > len) continue;
                    var to = p.mf.transform.worldToLocalMatrix;
                    if (!Cast(Get(p.mf.sharedMesh), to.MultiplyPoint3x4(eye), to.MultiplyPoint3x4(eye + dir.normalized * len))) continue;
                    v.blocked++;
                    if (!v.by.TryGetValue(p.owner, out var range)) v.by[p.owner] = range = new[] { frame, frame, 0 };
                    range[1] = frame; range[2]++;
                    break;
                }
            }
        }

        static bool Cast(Tree m, Vector3 a, Vector3 b)
        {
            var ray = new Ray(a, b - a); float len = (b - a).magnitude;
            var stack = new Stack<int>(); stack.Push(0);
            while (stack.Count > 0)
            {
                var n = m.nodes[stack.Pop()];
                if (!n.b.IntersectRay(ray, out float near) || near > len) continue;
                if (n.left >= 0) { stack.Push(n.left); stack.Push(n.right); continue; }
                for (int x = n.from; x < n.from + n.count; x++)
                {
                    int t = 3 * m.order[x];
                    if (Edge(a, b, m.v[m.t[t]], m.v[m.t[t + 1]], m.v[m.t[t + 2]])) return true;
                }
            }
            return false;
        }

        public static void Report()
        {
            foreach (var kv in hits)
                Debug.Log($"HITSUM {kv.Key} | frames {kv.Value.first}..{kv.Value.last} n {kv.Value.count} | max {kv.Value.depth * 1000f:F1} mm at {kv.Value.at}{(kv.Value.baseline ? " | 처음부터" : "")}");
            Debug.Log($"HITSUM done pairs {hits.Count}");
            foreach (var kv in views)
            {
                var v = kv.Value; var by = "";
                foreach (var b in v.by) by += $" {b.Key}[{b.Value[0]}..{b.Value[1]} n{b.Value[2]}]";
                Debug.Log($"SIGHT {kv.Key} | samples {v.n} | angle max {v.worstAngle:F1} deg | camera above work min {v.lowest * 1000f:F0} mm (below {v.below}) | blocked {v.blocked}{by}");
            }
        }

        static bool Same(Matrix4x4 a, Matrix4x4 b)
        {
            for (int i = 0; i < 16; i++) if (Mathf.Abs(a[i] - b[i]) > .0004f) return false;
            return true;
        }

        static Bounds Move(Bounds b, Matrix4x4 m)
        {
            var e = b.extents;
            var x = m.MultiplyVector(new Vector3(e.x, 0, 0)); var y = m.MultiplyVector(new Vector3(0, e.y, 0)); var z = m.MultiplyVector(new Vector3(0, 0, e.z));
            return new Bounds(m.MultiplyPoint3x4(b.center), 2 * new Vector3(Mathf.Abs(x.x) + Mathf.Abs(y.x) + Mathf.Abs(z.x),
                Mathf.Abs(x.y) + Mathf.Abs(y.y) + Mathf.Abs(z.y), Mathf.Abs(x.z) + Mathf.Abs(y.z) + Mathf.Abs(z.z)));
        }

        static bool Edge(Vector3 p, Vector3 q, Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 d = q - p, e1 = b - a, e2 = c - a, h = Vector3.Cross(d, e2);
            float det = Vector3.Dot(e1, h);
            if (det > -1e-14f && det < 1e-14f) return false;
            var s = p - a; float u = Vector3.Dot(s, h) / det; if (u < 0 || u > 1) return false;
            var k = Vector3.Cross(s, e1); float v = Vector3.Dot(d, k) / det; if (v < 0 || u + v > 1) return false;
            float t = Vector3.Dot(e2, k) / det;
            return t > 0 && t < 1;
        }

        // A 의 면이 B 의 면과 교차하면, B 안에 들어간 A 꼭짓점의 최대 깊이 (B 안에 없으면 반대로도 본다)
        static float Depth(Tree a, Tree b, Matrix4x4 m, float scale)
        {
            var av = new Dictionary<int, Vector3>();
            Vector3 A(int i) { if (!av.TryGetValue(i, out var p)) av[i] = p = m.MultiplyPoint3x4(a.v[i]); return p; }
            var crossA = new HashSet<int>(); var crossB = new HashSet<int>();
            var stack = new Stack<(int, int)>(); stack.Push((0, 0));
            int crossings = 0;
            while (stack.Count > 0 && crossings < 400)
            {
                var (i, j) = stack.Pop();
                Node na = a.nodes[i], nb = b.nodes[j];
                if (!Move(na.b, m).Intersects(nb.b)) continue;
                if (na.left >= 0 && (nb.left < 0 || na.count >= nb.count)) { stack.Push((na.left, j)); stack.Push((na.right, j)); continue; }
                if (nb.left >= 0) { stack.Push((i, nb.left)); stack.Push((i, nb.right)); continue; }
                for (int x = na.from; x < na.from + na.count; x++)
                {
                    int ta = 3 * a.order[x];
                    Vector3 p0 = A(a.t[ta]), p1 = A(a.t[ta + 1]), p2 = A(a.t[ta + 2]);
                    for (int y = nb.from; y < nb.from + nb.count; y++)
                    {
                        int tb = 3 * b.order[y];
                        Vector3 q0 = b.v[b.t[tb]], q1 = b.v[b.t[tb + 1]], q2 = b.v[b.t[tb + 2]];
                        if (Edge(p0, p1, q0, q1, q2) || Edge(p1, p2, q0, q1, q2) || Edge(p2, p0, q0, q1, q2)
                            || Edge(q0, q1, p0, p1, p2) || Edge(q1, q2, p0, p1, p2) || Edge(q2, q0, p0, p1, p2))
                        {
                            crossings++;
                            for (int k = 0; k < 3; k++) { crossA.Add(a.t[ta + k]); crossB.Add(b.t[tb + k]); }
                        }
                    }
                }
            }
            if (crossings == 0) return 0;
            float depth = 0; int n = 0, step = Mathf.Max(1, crossA.Count / 60);
            foreach (var i in crossA) if (n++ % step == 0) depth = Mathf.Max(depth, Inside(b, A(i)));
            var inv = m.inverse; n = 0; step = Mathf.Max(1, crossB.Count / 60);
            float scaleA = 1f / Mathf.Max(1e-6f, inv.MultiplyVector(Vector3.right).magnitude);
            foreach (var i in crossB) if (n++ % step == 0) depth = Mathf.Max(depth, Inside(a, inv.MultiplyPoint3x4(b.v[i])) * scaleA);
            return depth * Mathf.Abs(scale);
        }

        // 점이 메시 안이면 가장 가까운 면까지 거리, 밖이면 0 (세 방향 중 둘 이상이 홀수 번 지나면 안)
        static readonly Vector3[] Rays = { new Vector3(.577f, .578f, .576f), new Vector3(-.7f, .1f, .707f), new Vector3(.2f, -.95f, -.24f) };
        static float Inside(Tree m, Vector3 p)
        {
            if (!m.nodes[0].b.Contains(p)) return 0;
            int odd = 0;
            var stack = new Stack<int>();
            foreach (var dir in Rays)
            {
                int count = 0; var ray = new Ray(p, dir); var far = p + dir.normalized * (m.nodes[0].b.size.magnitude * 2f);
                stack.Push(0);
                while (stack.Count > 0)
                {
                    var n = m.nodes[stack.Pop()];
                    if (!n.b.IntersectRay(ray)) continue;
                    if (n.left >= 0) { stack.Push(n.left); stack.Push(n.right); continue; }
                    for (int x = n.from; x < n.from + n.count; x++)
                    {
                        int t = 3 * m.order[x];
                        if (Edge(p, far, m.v[m.t[t]], m.v[m.t[t + 1]], m.v[m.t[t + 2]])) count++;
                    }
                }
                odd += count & 1;
            }
            if (odd < 2) return 0;
            float best = float.MaxValue;
            stack.Push(0);
            while (stack.Count > 0)
            {
                var n = m.nodes[stack.Pop()];
                if (n.b.SqrDistance(p) >= best) continue;
                if (n.left >= 0) { stack.Push(n.left); stack.Push(n.right); continue; }
                for (int x = n.from; x < n.from + n.count; x++)
                {
                    int t = 3 * m.order[x];
                    best = Mathf.Min(best, Distance2(p, m.v[m.t[t]], m.v[m.t[t + 1]], m.v[m.t[t + 2]]));
                }
            }
            return Mathf.Sqrt(best);
        }

        static float Distance2(Vector3 p, Vector3 a, Vector3 b, Vector3 c)
        {
            Vector3 ab = b - a, ac = c - a, n = Vector3.Cross(ab, ac);
            float area = n.sqrMagnitude;
            if (area > 1e-20f)
            {
                var ap = p - a;
                float w = Vector3.Dot(Vector3.Cross(ab, ap), n) / area, v = Vector3.Dot(Vector3.Cross(ap, ac), n) / area;
                if (v >= 0 && w >= 0 && v + w <= 1) { float d = Vector3.Dot(ap, n); return d * d / area; }
            }
            float Seg(Vector3 s, Vector3 e) { var d = e - s; float t = Mathf.Clamp01(Vector3.Dot(p - s, d) / Mathf.Max(1e-20f, d.sqrMagnitude)); return (p - s - d * t).sqrMagnitude; }
            return Mathf.Min(Seg(a, b), Mathf.Min(Seg(b, c), Seg(c, a)));
        }
    }
}
