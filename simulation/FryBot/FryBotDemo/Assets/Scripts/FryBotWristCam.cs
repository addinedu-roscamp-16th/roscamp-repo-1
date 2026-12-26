// 손목 카메라: 그리퍼 윗면의 쐐기 받침 → 짧은 목 → 둥근 사각 케이스 → 검은 렌즈, 뒤쪽 케이블.
// 치수는 실물 사진의 그리퍼 폭과 비교한 추정값(mm)이며 실측이 아니다.
// -frybotCamShots <폴더> 를 주면 확인용 정지 사진과 겹침 검사 로그를 남긴다 (없으면 동작 변화 없음).
using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    public static class FryBotWristCam
    {
        public static readonly string[] Robots = { "robot1", "robot3" };   // robot2(웍)는 제외
        public const string NodeName = "WristCam";

        const float TopX = -0.012f;        // 그리퍼 메시에서 윗면 (구멍이 있는 평면)
        const float Tilt = 30f;            // 렌즈가 손가락 축에서 아래로 숙인 각 (도)

        public static void Attach(FryBotWorld world)
        {
            var white = world.Mat(new Color(.93f, .93f, .93f), 0f, .45f);
            var black = world.Mat(new Color(.045f, .045f, .05f), 0f, .4f);
            var glass = world.Mat(new Color(.08f, .10f, .16f), .3f, .92f);
            foreach (var id in Robots)
            {
                var root = new GameObject(NodeName).transform;
                root.SetParent(world.kitchen.nodes[id + "_gripper"], false);
                root.localPosition = new Vector3(TopX, 0, 0);
                // 카메라 좌표: x 좌우, y 그리퍼 윗면 위쪽, z 손가락 방향
                root.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.left);
                Build(root, white, black, glass);
            }
            var args = System.Environment.GetCommandLineArgs();
            int i = System.Array.IndexOf(args, "-frybotCamShots");
            if (i >= 0 && i + 1 < args.Length)
                new GameObject("WristCamShots").AddComponent<FryBotWristCamShots>().Init(world, args[i + 1]);
        }

        // 카메라 시점이 팔 링크 안쪽에 들어가면 그 링크는 원래 안 보여야 하는데,
        // 메시의 틈이 검은 실처럼 비친다. 그 프레임 동안만 그 링크를 끈다.
        static Renderer[] links;
        static readonly HashSet<Renderer> hidden = new HashSet<Renderer>();
        static readonly Dictionary<Mesh, (Vector3[] v, int[] t)> meshData = new Dictionary<Mesh, (Vector3[], int[])>();

        public static void HideEnclosing(Camera cam)
        {
            if (links == null)
            {
                var list = new List<Renderer>();
                foreach (var r in Object.FindObjectsByType<MeshRenderer>(FindObjectsSortMode.None))
                {
                    var mf = r.GetComponent<MeshFilter>();
                    if (mf != null && mf.sharedMesh != null && mf.sharedMesh.name.StartsWith("link_")) list.Add(r);
                }
                links = list.ToArray();
            }
            var p = cam.transform.position;
            foreach (var r in links)
            {
                if (r == null) continue;
                bool inside = r.bounds.Contains(p) && Inside(r, p);
                r.enabled = !inside;
                if (inside && hidden.Add(r)) Debug.Log($"Camera inside {r.transform.parent.name} at {p.ToString("F3")}: link hidden while inside");
            }
        }

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        static void ResetCameraOcclusion()
        {
            links = null;
            hidden.Clear();
            meshData.Clear();
        }

        static bool Inside(Renderer r, Vector3 world)
        {
            var mesh = r.GetComponent<MeshFilter>().sharedMesh;
            if (!meshData.TryGetValue(mesh, out var m)) meshData[mesh] = m = (mesh.vertices, mesh.triangles);
            var o = r.transform.InverseTransformPoint(world);
            int odd = 0;
            foreach (var dir in new[] { new Vector3(.577f, .577f, .577f), new Vector3(-.7f, .1f, .707f), new Vector3(.2f, -.95f, -.24f) })
            {
                int hits = 0;
                for (int i = 0; i < m.t.Length; i += 3)
                {
                    Vector3 a = m.v[m.t[i]], e1 = m.v[m.t[i + 1]] - a, e2 = m.v[m.t[i + 2]] - a, h = Vector3.Cross(dir, e2);
                    float det = Vector3.Dot(e1, h);
                    if (det > -1e-12f && det < 1e-12f) continue;
                    var s = o - a; float u = Vector3.Dot(s, h) / det; if (u < 0 || u > 1) continue;
                    var q = Vector3.Cross(s, e1); float v = Vector3.Dot(dir, q) / det; if (v < 0 || u + v > 1) continue;
                    if (Vector3.Dot(e2, q) / det > 0) hits++;
                }
                odd += hits & 1;
            }
            return odd >= 2;
        }

        static void Build(Transform root, Material white, Material black, Material glass)
        {
            // 쐐기 받침: 손목 쪽이 높고 손가락 쪽으로 낮아짐
            const float w = 15.5f, z0 = 7f, z1 = 30f, hBack = 19f, hFront = 9f;
            var p = new[]
            {
                new Vector3(-w, -.4f, z0), new Vector3(w, -.4f, z0), new Vector3(w, -.4f, z1), new Vector3(-w, -.4f, z1),
                new Vector3(-w, hBack, z0), new Vector3(w, hBack, z0), new Vector3(w, hFront, z1), new Vector3(-w, hFront, z1),
            };
            Solid(root, "wedge", white, p, new[] { 0,1,2,3,  4,5,6,7,  0,1,5,4,  3,2,6,7,  0,3,7,4,  1,2,6,5 });

            var rot = Quaternion.Euler(Tilt, 0, 0);          // z = 렌즈 방향(앞-아래), y = 케이스 높이 방향
            Vector3 d = rot * Vector3.up;
            Vector3 foot = new Vector3(0, 13.5f, 18.5f);     // 쐐기 경사면 가운데

            var neck = Child(root, "neck", foot + d * 5f, rot);
            Box(neck, "neckBody", white, 27f, 16f, 1.5f, new[] { V(-6f, 0), V(5f, 0) });

            var head = Child(root, "head", foot + d * 28f, rot);
            // 케이스: 뒤판 + 앞판(가장자리 모따기), 사이의 얇은 이음선
            Box(head, "caseBack", white, 44f, 38f, 3.5f, new[] { V(-6.5f, .8f), V(-5.7f, 0), V(-2.2f, 0) });
            Box(head, "caseSeam", white, 43f, 37f, 3f, new[] { V(-2.2f, 0), V(-1.7f, 0) });
            Box(head, "caseFront", white, 44f, 38f, 3.5f, new[] { V(-1.7f, 0), V(3.5f, 0), V(6.5f, 2.6f) });
            Box(head, "backBump", white, 24f, 17f, 2f, new[] { V(-11.5f, 1f), V(-10.5f, 0), V(-6.4f, 0) }, new Vector3(0, 6f, 0));
            foreach (float x in new[] { -17.5f, 17.5f })
                foreach (float y in new[] { -14.5f, 14.5f })
                    Disc(head, "screw", black, 4.6f, -7.8f, -6.4f, new Vector3(x, y, 0));
            // 렌즈
            var axis = new Vector3(0, -2.5f, 0);
            Disc(head, "lensBase", black, 17f, 6.3f, 8.5f, axis);
            Disc(head, "lensBarrel", black, 13.5f, 8.5f, 15.5f, axis);
            for (float z = 9.2f; z < 15f; z += 1.6f) Disc(head, "lensThread", black, 14.4f, z, z + .7f, axis);
            Disc(head, "lensHood", black, 16f, 15.5f, 21.5f, axis);
            Disc(head, "lensGlass", glass, 10.5f, 21.4f, 21.8f, axis);

            // 케이블: 케이스 뒤 → 손목 쪽으로 감겨 아래로
            Vector3 H(float x, float y, float z) => foot + d * 28f + rot * new Vector3(x, y, z);
            var path = new[]
            {
                H(9f, 4f, -9f), H(13f, 2f, -13f), new Vector3(19f, 30f, 5f), new Vector3(20f, 14f, 1f),     // 받침 옆으로 붙여서
                new Vector3(21f, 2f, -5f), new Vector3(19f, -14f, -10f), new Vector3(9f, -18f, -12f),     // 끝은 손목 관절 안으로
            };
            Tube(root, "cable", black, path, 2f);
            Tube(root, "cableSleeve", black, new[] { H(8.5f, 4f, -8f), H(11f, 4f, -13f), H(13.5f, 4f, -17f) }, 3f);
        }

        static Vector2 V(float z, float inset) => new Vector2(z, inset);

        static Transform Child(Transform parent, string name, Vector3 mm, Quaternion rot)
        {
            var t = new GameObject(name).transform;
            t.SetParent(parent, false);
            t.localPosition = mm * .001f;
            t.localRotation = rot;
            return t;
        }

        // 원기둥 (z0~z1)
        static void Disc(Transform parent, string name, Material m, float dia, float z0, float z1, Vector3 at)
            => Box(parent, name, m, dia, dia, dia / 2, new[] { V(z0, 0), V(z1, 0) }, at);

        // 모서리가 둥근 사각형(w x h, 반지름 r)을 z 방향 단면 목록(z, 안쪽 들임)으로 이어 만든 볼록 입체
        static void Box(Transform parent, string name, Material m, float w, float h, float r, Vector2[] rings, Vector3 at = default)
        {
            const int Q = 8;
            var pts = new List<Vector3>();
            foreach (var ring in rings)
                for (int c = 0; c < 4; c++)
                    for (int i = 0; i <= Q; i++)
                    {
                        float a = (c * 90f + i * 90f / Q) * Mathf.Deg2Rad;
                        float cx = (c == 0 || c == 3 ? 1 : -1) * (w / 2 - r), cy = (c < 2 ? 1 : -1) * (h / 2 - r);
                        float rr = Mathf.Max(.1f, r - ring.y);
                        pts.Add(at + new Vector3(cx + rr * Mathf.Cos(a), cy + rr * Mathf.Sin(a), ring.x));
                    }
            int n = 4 * (Q + 1);
            var quads = new List<int>();
            for (int k = 0; k + 1 < rings.Length; k++)
                for (int i = 0; i < n; i++)
                    quads.AddRange(new[] { k * n + i, k * n + (i + 1) % n, (k + 1) * n + (i + 1) % n, (k + 1) * n + i });
            int last = (rings.Length - 1) * n;
            for (int i = 1; i + 1 < n; i++)
            {
                quads.AddRange(new[] { 0, i, i + 1, i + 1 });
                quads.AddRange(new[] { last, last + i, last + i + 1, last + i + 1 });
            }
            Solid(parent, name, m, pts.ToArray(), quads.ToArray());
        }

        // 볼록 입체: 면마다 정점을 따로 두고, 바깥을 향하도록 감는 방향을 맞춘다.
        static void Solid(Transform parent, string name, Material m, Vector3[] mm, int[] quads)
        {
            var center = Vector3.zero;
            foreach (var p in mm) center += p;
            center /= mm.Length;
            var v = new List<Vector3>();
            for (int q = 0; q < quads.Length; q += 4)
                foreach (var tri in new[] { new[] { 0, 1, 2 }, new[] { 0, 2, 3 } })
                {
                    Vector3 a = mm[quads[q + tri[0]]], b = mm[quads[q + tri[1]]], c = mm[quads[q + tri[2]]];
                    var normal = Vector3.Cross(b - a, c - a);
                    if (normal.sqrMagnitude < 1e-8f) continue;
                    if (Vector3.Dot(normal, (a + b + c) / 3 - center) < 0) (b, c) = (c, b);
                    v.Add(a * .001f); v.Add(b * .001f); v.Add(c * .001f);
                }
            Part(parent, name, m, v);
        }

        static void Tube(Transform parent, string name, Material m, Vector3[] ctrl, float radius)
        {
            var path = new List<Vector3>();
            for (int i = 0; i + 1 < ctrl.Length; i++)
                for (int s = 0; s < 10; s++)
                {
                    Vector3 p0 = ctrl[Mathf.Max(0, i - 1)], p1 = ctrl[i], p2 = ctrl[i + 1], p3 = ctrl[Mathf.Min(ctrl.Length - 1, i + 2)];
                    float t = s / 10f;
                    path.Add(.5f * (2 * p1 + (p2 - p0) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (3 * p1 - p0 - 3 * p2 + p3) * t * t * t));
                }
            path.Add(ctrl[ctrl.Length - 1]);
            const int N = 10;
            var ring = new Vector3[path.Count, N];
            var side = Vector3.right;
            for (int i = 0; i < path.Count; i++)
            {
                var dir = (path[Mathf.Min(i + 1, path.Count - 1)] - path[Mathf.Max(i - 1, 0)]).normalized;
                side = Vector3.ProjectOnPlane(side, dir).normalized;
                var up = Vector3.Cross(dir, side);
                for (int k = 0; k < N; k++)
                {
                    float a = k * 2 * Mathf.PI / N;
                    ring[i, k] = path[i] + (side * Mathf.Cos(a) + up * Mathf.Sin(a)) * radius;
                }
            }
            var v = new List<Vector3>();
            for (int i = 0; i + 1 < path.Count; i++)
                for (int k = 0; k < N; k++)
                {
                    Vector3 a = ring[i, k], b = ring[i, (k + 1) % N], c = ring[i + 1, (k + 1) % N], e = ring[i + 1, k];
                    foreach (var tri in new[] { new[] { a, b, c }, new[] { a, c, e } })
                    {
                        var x = tri[1]; var y = tri[2];
                        if (Vector3.Dot(Vector3.Cross(x - tri[0], y - tri[0]), (tri[0] + x + y) / 3 - (path[i] + path[i + 1]) / 2) < 0) (x, y) = (y, x);
                        v.Add(tri[0] * .001f); v.Add(x * .001f); v.Add(y * .001f);
                    }
                }
            Part(parent, name, m, v);
        }

        static void Part(Transform parent, string name, Material m, List<Vector3> v)
        {
            var mesh = new Mesh { name = name };
            mesh.SetVertices(v);
            var idx = new int[v.Count];
            for (int i = 0; i < idx.Length; i++) idx[i] = i;
            mesh.triangles = idx;
            mesh.RecalculateNormals();
            mesh.RecalculateBounds();
            var go = new GameObject(name);
            go.transform.SetParent(parent, false);
            go.AddComponent<MeshFilter>().sharedMesh = mesh;
            go.AddComponent<MeshRenderer>().sharedMaterial = m;
        }
    }
}
