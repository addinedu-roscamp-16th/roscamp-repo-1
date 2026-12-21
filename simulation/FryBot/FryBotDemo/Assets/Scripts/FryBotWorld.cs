// StreamingAssets/FryBot/scene.json + meshes/*.bin 을 읽어 주방·매장·로봇을 만든다
// (tools/build_package.py 가 만든 데이터. 좌표는 이미 Unity 좌표, 단위 m)
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.Rendering;

namespace FryBot
{
    public class Joint
    {
        public Transform t;
        public Quaternion rest;
        public Vector3 axis;
        public float angle;
        // ROS 관절 각도(rad) → Unity: 손 방향이 바뀌어 반대 방향으로 돌림
        public void Set(float rad) { angle = rad; t.localRotation = rest * Quaternion.AngleAxis(-rad * Mathf.Rad2Deg, axis); }
    }

    public class Arm
    {
        public string id, label;
        public Joint[] joints;
        public float[] home;
        public Transform root, tool;
        public void Set(IList<float> q) { for (int i = 0; i < joints.Length && i < q.Count; i++) joints[i].Set(q[i]); }
    }

    public class Model
    {
        public Transform root;
        public Dictionary<string, Transform> nodes = new Dictionary<string, Transform>();
        public Dictionary<string, Joint> joints = new Dictionary<string, Joint>();
    }

    public class FryBotWorld : MonoBehaviour
    {
        public Dictionary<string, object> data;
        public Model kitchen, store;
        public Dictionary<string, Arm> arms = new Dictionary<string, Arm>();
        public Dictionary<string, Vector3> navNodes = new Dictionary<string, Vector3>();
        public List<string[]> navEdges = new List<string[]>();
        public Dictionary<string, Vector3> tables = new Dictionary<string, Vector3>();
        public Dictionary<string, float> dockYaw = new Dictionary<string, float>();
        public List<object> motions;
        public float storeFloorY;

        readonly Dictionary<string, Mesh> meshCache = new Dictionary<string, Mesh>();
        readonly Dictionary<string, Material> matCache = new Dictionary<string, Material>();
        string dir;

        public void Load()
        {
            dir = Path.Combine(Application.streamingAssetsPath, "FryBot");
            data = MiniJson.D(MiniJson.Parse(File.ReadAllText(Path.Combine(dir, "scene.json"))));
            var models = MiniJson.D(data["models"]);
            kitchen = Build("kitchen", MiniJson.L(models["kitchen"]), transform);
            store = Build("store", MiniJson.L(models["store"]), transform);

            var robots = MiniJson.D(data["robots"]);
            foreach (var kv in robots)
            {
                var r = MiniJson.D(kv.Value);
                var names = MiniJson.L(r["joints"]);
                var arm = new Arm { id = kv.Key, label = (string)r["label"], joints = new Joint[names.Count] };
                for (int i = 0; i < names.Count; i++) arm.joints[i] = kitchen.joints[(string)names[i]];
                var h = MiniJson.L(r["home"]);
                arm.home = new float[h.Count];
                for (int i = 0; i < h.Count; i++) arm.home[i] = MiniJson.F(h[i]);
                arm.root = kitchen.nodes[kv.Key + "_g_base"];
                arm.tool = kitchen.nodes[kv.Key + "_joint6_flange"];
                arm.Set(arm.home);
                arms[kv.Key] = arm;
            }

            var st = MiniJson.D(data["store"]);
            foreach (var kv in MiniJson.D(st["nodes"])) navNodes[kv.Key] = MiniJson.V3(kv.Value);
            foreach (var e in MiniJson.L(st["edges"])) { var l = MiniJson.L(e); navEdges.Add(new[] { (string)l[0], (string)l[1] }); }
            foreach (var kv in MiniJson.D(st["tables"])) tables[kv.Key] = MiniJson.V3(kv.Value);
            foreach (var kv in MiniJson.D(st["docks"])) dockYaw[kv.Key] = MiniJson.F(kv.Value);
            storeFloorY = MiniJson.F(st["floor_y"]);
            motions = MiniJson.L(data["motions"]);
        }

        public Model BuildPinky(string name)
        {
            var models = MiniJson.D(data["models"]);
            return Build(name, MiniJson.L(models["pinky"]), transform);
        }

        public Model Build(string name, List<object> nodes, Transform parent)
        {
            var m = new Model();
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            m.root = go.transform;
            var list = new List<Transform>();
            foreach (var o in nodes)
            {
                var n = MiniJson.D(o);
                var t = new GameObject((string)n["name"]).transform;
                int p = (int)(double)n["parent"];
                t.SetParent(p < 0 ? m.root : list[p], false);
                t.localPosition = MiniJson.V3(n["pos"]);
                t.localRotation = MiniJson.Q(n["rot"]);
                list.Add(t);
                m.nodes[t.name] = t;
                if (n["joint"] != null)
                {
                    var j = MiniJson.D(n["joint"]);
                    m.joints[(string)j["name"]] = new Joint { t = t, rest = t.localRotation, axis = MiniJson.V3(j["axis"]).normalized };
                }
                foreach (var vo in MiniJson.L(n["visuals"]))
                {
                    var v = MiniJson.D(vo);
                    var vg = new GameObject("mesh");
                    vg.transform.SetParent(t, false);
                    vg.AddComponent<MeshFilter>().sharedMesh = LoadMesh((string)v["mesh"]);
                    var mr = vg.AddComponent<MeshRenderer>();
                    mr.sharedMaterial = Mat(MiniJson.C(v["color"]), MiniJson.F(v["metal"]), MiniJson.F(v["smooth"]));
                    mr.shadowCastingMode = ShadowCastingMode.On;
                }
            }
            return m;
        }

        public Mesh LoadMesh(string file)
        {
            if (meshCache.TryGetValue(file, out var cached)) return cached;
            var b = File.ReadAllBytes(Path.Combine(dir, "meshes", file));
            int nv = System.BitConverter.ToInt32(b, 0), nt = System.BitConverter.ToInt32(b, 4);
            var v = new Vector3[nv];
            var n = new Vector3[nv];
            var idx = new int[nt * 3];
            int o = 8;
            for (int i = 0; i < nv; i++, o += 12) v[i] = new Vector3(System.BitConverter.ToSingle(b, o), System.BitConverter.ToSingle(b, o + 4), System.BitConverter.ToSingle(b, o + 8));
            for (int i = 0; i < nv; i++, o += 12) n[i] = new Vector3(System.BitConverter.ToSingle(b, o), System.BitConverter.ToSingle(b, o + 4), System.BitConverter.ToSingle(b, o + 8));
            for (int i = 0; i < idx.Length; i++, o += 4) idx[i] = System.BitConverter.ToInt32(b, o);
            // 미끄럼틀 STL의 면이 안쪽을 향하는 경우만 보정한다.
            // 원본이 수정되어 다시 패키징되면 바깥쪽 면은 그대로 둔다.
            if (file.StartsWith("slide1_") || file.StartsWith("slide2_"))
            {
                double volume6 = 0;
                for (int i = 0; i < idx.Length; i += 3)
                    volume6 += Vector3.Dot(v[idx[i]], Vector3.Cross(v[idx[i + 1]], v[idx[i + 2]]));
                if (volume6 < 0)
                {
                    for (int i = 0; i < idx.Length; i += 3)
                        (idx[i + 1], idx[i + 2]) = (idx[i + 2], idx[i + 1]);
                    for (int i = 0; i < n.Length; i++) n[i] = -n[i];
                }
            }
            var mesh = new Mesh { name = file, indexFormat = nv > 65000 ? IndexFormat.UInt32 : IndexFormat.UInt16 };
            mesh.vertices = v;
            mesh.normals = n;
            mesh.triangles = idx;
            mesh.RecalculateBounds();
            meshCache[file] = mesh;
            return mesh;
        }

        public Material Mat(Color c, float metal, float smooth)
        {
            string key = $"{c.r:F3},{c.g:F3},{c.b:F3},{metal:F2},{smooth:F2}";
            if (matCache.TryGetValue(key, out var m)) return m;
            m = new Material(Shader.Find("Standard")) { color = c, enableInstancing = true };
            m.SetFloat("_Metallic", metal);
            m.SetFloat("_Glossiness", smooth);
            matCache[key] = m;
            return m;
        }

        // ── 매장 길찾기 (노드 그래프, 거리 최소) ──
        public List<string> FindPath(string from, string to)
        {
            var dist = new Dictionary<string, float>();
            var prev = new Dictionary<string, string>();
            var open = new List<string>(navNodes.Keys);
            foreach (var k in open) dist[k] = float.MaxValue;
            dist[from] = 0;
            while (open.Count > 0)
            {
                open.Sort((a, b) => dist[a].CompareTo(dist[b]));
                var u = open[0];
                open.RemoveAt(0);
                if (u == to) break;
                foreach (var e in navEdges)
                {
                    string w = e[0] == u ? e[1] : e[1] == u ? e[0] : null;
                    if (w == null || !open.Contains(w)) continue;
                    float d = dist[u] + Vector3.Distance(navNodes[u], navNodes[w]);
                    if (d < dist[w]) { dist[w] = d; prev[w] = u; }
                }
            }
            var path = new List<string> { to };
            while (path[0] != from) path.Insert(0, prev[path[0]]);
            return path;
        }
    }
}
