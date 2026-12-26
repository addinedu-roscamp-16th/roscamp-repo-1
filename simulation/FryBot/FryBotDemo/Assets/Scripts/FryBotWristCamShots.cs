// 확인용 (-frybotCamShots <폴더>): 손목 카메라 근접·전체 사진과 겹침 검사. 평소 재생에는 생성되지 않는다.
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace FryBot
{
    public class FryBotWristCamShots : MonoBehaviour
    {
        FryBotWorld world;
        string dir;
        Camera cam;
        int frame;
        int checkedPoses;
        readonly Dictionary<Mesh, Vector3[]> jawRest = new Dictionary<Mesh, Vector3[]>();
        float stepTime;
        string stage;
        readonly HashSet<string> shotHits = new HashSet<string>();
        readonly Dictionary<string, int> hits = new Dictionary<string, int>();
        readonly Dictionary<Mesh, (Vector3[] v, int[] t)> cache = new Dictionary<Mesh, (Vector3[], int[])>();

        public void Init(FryBotWorld w, string folder)
        {
            world = w; dir = folder;
            Directory.CreateDirectory(dir);
        }

        Transform Grip(string id) => world.kitchen.nodes[id + "_gripper"];

        // 시연을 재생하지 않는다. 장면이 만들어진 직후 정지 자세만 잡아 찍고 바로 끝낸다.
        void LateUpdate()
        {
            if (++frame != 3) return;
            cam = new GameObject("shot camera").AddComponent<Camera>();
            cam.enabled = false;
            var data = MiniJson.D(MiniJson.Parse(File.ReadAllText(Path.Combine(Application.streamingAssetsPath, "FryBot/cook_v2.json"))));
            var args = System.Environment.GetCommandLineArgs();
            if (System.Array.IndexOf(args, "-frybotCands") >= 0) { Candidates(data); Application.Quit(); return; }
            if (System.Array.IndexOf(args, "-frybotBasket") >= 0) { StartCoroutine(BasketScene(data)); return; }
            CloseUps(data);
            Sweep(data);
            foreach (var kv in hits) Debug.Log($"CAMHIT total {kv.Key}: {kv.Value} poses");
            Debug.Log($"CAMSHOT done, checked poses {checkedPoses}, hit pairs {hits.Count}");
            Application.Quit();
        }

        // 조리 시각 until 까지의 집기·놓기를 정지 자세로 반영해 그 순간의 장면을 만든다.
        Transform SetState(Dictionary<string, object> data, float until)
        {
            var tracks = MiniJson.D(data["tracks"]);
            var pinky = GameObject.Find("Pinky_H1").transform;
            pinky.SetPositionAndRotation(world.navNodes["D1_STOP"], Quaternion.identity);
            Transform held = null;
            foreach (var o in MiniJson.L(data["events"]))
            {
                var e = MiniJson.D(o);
                float et = MiniJson.F(e["t"]);
                if (et > until) break;
                string type = (string)e["type"];
                if (type != "attach" && type != "detach") continue;
                string rid = (string)e["rid"];
                world.arms[rid].Set(Pose(MiniJson.L(tracks[rid]), et));
                var item = Item((string)e["obj"]);
                if (type == "attach") { item.SetParent(Grip(rid), true); held = item; continue; }
                item.SetParent((string)e["place"] == "tray" ? pinky : world.kitchen.root, true);
                if ((string)e["place"] == "slide") item.position = new Vector3(-.476f, .101f, .819f);
                held = null;
            }
            foreach (var kv in tracks) world.arms[kv.Key].Set(Pose(MiniJson.L(kv.Value), until));
            return held;
        }

        void Candidates(Dictionary<string, object> data)
        {
            SetState(data, 70.8f);
            var look = FryBotDirector.GrabCamLook;
            int k = 0;
            foreach (float yaw in new[] { 60f, 90f, 115f, 140f, 165f, 200f })
                foreach (float pitch in new[] { 30f, 45f, 62f })
                {
                    float y = yaw * Mathf.Deg2Rad, p = pitch * Mathf.Deg2Rad;
                    var pos = look + new Vector3(Mathf.Sin(y) * Mathf.Cos(p), Mathf.Sin(p), Mathf.Cos(y) * Mathf.Cos(p)) * .46f;
                    Shot($"cand_{k:D2}", pos, look, Vector3.up, 40f, 640, 360);
                    Debug.Log($"CAND {k++} yaw {yaw} pitch {pitch} pos {pos.ToString("F4")}");
                }
        }

        // '빈 바구니 반납' 장면: 팀 수정본 화면에서 복원한 고정 시점 (PnP), 110 프레임.
        // 관절은 정지 자세 몇 개를 역기구학으로 구해 부드럽게 잇는다 (급변 없음).
        System.Collections.IEnumerator BasketScene(Dictionary<string, object> data)
        {
            // 연출 코루틴을 멈춰 장면을 고정하고, 한 프레임에 한 장씩 찍는다 (한 프레임에 몰아 찍으면 메모리가 쌓임).
            var director = FindFirstObjectByType<FryBotDirector>();
            director.StopAllCoroutines(); director.enabled = false;
            var arm = world.arms["robot1"];
            var tracks = MiniJson.D(data["tracks"]);
            var basket = world.kitchen.nodes["basket"];
            var home = (pos: basket.position, rot: basket.rotation);   // SetState 전의 원래 자리
            var held = SetState(data, 100.8f);                       // 바구니를 다시 잡은 직후
            var grip = Grip("robot1");
            var pickQ = Angles(arm);
            var start = Pose(MiniJson.L(tracks["robot1"]), 108.2f);  // 치킨을 다 담은 자세
            var goal = home.pos + FryBotDirector.RightBin;
            // 바구니는 계속 수평·통과 같은 방향. 화면 안의 점에서 튀김통 위로 곧게 옮긴 뒤 수직으로 내린다.
            // 잡는 점(손가락 사이)은 그대로 두고 그리퍼만 조 축으로 48도 눕혀 잡는다: 오른쪽 통까지 수평으로 닿는 자세.
            var pad = new Vector3(-.008f, .098f, 0);
            var tilt48 = Quaternion.AngleAxis(-48f, Vector3.forward);
            held.localPosition = pad + tilt48 * (held.localPosition - pad);
            held.localRotation = tilt48 * held.localRotation;
            var visible = new Vector3(goal.x, .215f, .420f);
            var over = goal + Vector3.up * .065f;
            var rot = home.rot;
            var down = Solve(arm, held, goal, rot, new[] { 1.9816f, 1.9279f, -.1932f, .1812f, -.6602f, 1.0405f }, .08f, null);
            // 관절은 내려놓은 자세에서 거꾸로 이어 풀어 프레임 사이가 끊기지 않게 한다
            var qs = new float[110][];
            var seed = down; float worstPos = 0, worstAng = 0;
            for (int f = 88; f >= 0; f--)
            {
                var at = f >= 52 ? Vector3.Lerp(over, goal, Smooth01((f - 52) / 36f))
                                 : Vector3.Lerp(visible, over, Smooth01(f / 52f));
                seed = qs[f] = Solve(arm, held, at, rot, seed, .08f, null);
                arm.Set(seed);
                worstPos = Mathf.Max(worstPos, Vector3.Distance(held.position, at));
                worstAng = Mathf.Max(worstAng, Quaternion.Angle(held.rotation, rot));
            }
            for (int f = 89; f < 110; f++) qs[f] = down;
            // 그리퍼를 벌린 뒤 손잡이 끝 쪽으로 곧게 빠진다
            arm.Set(down);
            var gp = grip.position; var gr = grip.rotation;
            seed = down;
            for (int f = 98; f < 110; f++)
            {
                var off = new Vector3(0, .016f, -.034f) * Smooth01((f - 97) / 12f);
                seed = qs[f] = Solve(arm, grip, gp + off, gr, seed, .08f, null);
            }
            Debug.Log($"BASKET path error {worstPos * 1000f:F2} mm, {worstAng:F2} deg");
            var cp = new Vector3(-.02238f, .99665f, .00383f);
            var fwd = new Vector3(-.37707f, -.77238f, .51113f);
            var up = new Vector3(-.42285f, .63455f, .64695f);
            float[] prev = null, prev2 = null; float worst = 0, accel = 0; Vector3 released = Vector3.zero;
            var jaws = grip.GetComponentInChildren<MeshFilter>().mesh;
            var rest = jaws.vertices;
            for (int f = 0; f < 110; f++)
            {
                var q = qs[f];
                arm.Set(q);
                if (f == 90) { held.SetParent(world.kitchen.root, true); released = held.position; Debug.Log($"BASKET release offset {Vector3.Distance(held.position, goal) * 1000f:F2} mm, angle {Quaternion.Angle(held.rotation, rot):F2} deg"); }
                Widen(jaws, rest, f < 90 ? .031f : Mathf.Lerp(.031f, .05f, Smooth01((f - 90) / 8f)));
                for (int i = 0; prev != null && i < q.Length; i++)
                {
                    worst = Mathf.Max(worst, Mathf.Abs(q[i] - prev[i]) * Mathf.Rad2Deg);
                    if (prev2 != null) accel = Mathf.Max(accel, Mathf.Abs(q[i] - 2 * prev[i] + prev2[i]) * Mathf.Rad2Deg);
                }
                prev2 = prev; prev = q;
                if (f % 6 == 0) Debug.Log($"BASKET f {f} q {string.Join(",", System.Array.ConvertAll(q, x => Mathf.RoundToInt(x * Mathf.Rad2Deg)))} pos {held.position.ToString("F3")}");
                Shot($"b{f:D03}", cp, cp + fwd, up, 40.25f, 1920, 1080);
                stage = "basket frame " + f;
                foreach (var id in FryBotWristCam.Robots) Check(id);
                yield return null;
            }
            Debug.Log($"CAMSHOT basket done: max joint step {worst:F2} deg/frame, max step change {accel:F2}, basket moved after release {Vector3.Distance(released, held.position) * 1000f:F2} mm, hit pairs {hits.Count}");
            Application.Quit();
        }

        static float Smooth01(float x) { x = Mathf.Clamp01(x); return x * x * (3 - 2 * x); }

        static void Widen(Mesh mesh, Vector3[] rest, float gap)
        {
            var v = new Vector3[rest.Length];
            for (int i = 0; i < v.Length; i++)
                v[i] = rest[i] + Vector3.forward * ((gap - .015f) * Mathf.Sign(rest[i].z) * Mathf.SmoothStep(0, .5f, (rest[i].y - .048f) / .026f));
            mesh.vertices = v;
            mesh.RecalculateBounds();
        }

        static float[] Angles(Arm arm)
        {
            var q = new float[arm.joints.Length];
            for (int i = 0; i < q.Length; i++) q[i] = arm.joints[i].angle;
            return q;
        }

        static float[] Mix(float[] a, float[] b, float t)
        {
            t = Mathf.Clamp01(t); t = t * t * (3 - 2 * t);
            var q = new float[a.Length];
            for (int i = 0; i < q.Length; i++) q[i] = Mathf.Lerp(a[i], b[i], t);
            return q;
        }

        // 노드(바구니·그리퍼)를 목표 자세에 맞추는 수치 역기구학. 여러 출발값 중 오차가 작고 seed 에 가까운 해를 고른다.
        float[] Solve(Arm arm, Transform node, Vector3 pos, Quaternion rot, float[] seed, float yawWeight, string name)
        {
            float[] Error(float[] at)
            {
                arm.Set(at);
                var dp = pos - node.position;
                var want = node.rotation * Quaternion.Inverse(rot);
                var tilt = Vector3.Cross(want * Vector3.up, Vector3.up) * .08f;
                var f = want * Vector3.forward; f.y = 0;
                float yaw = Vector3.SignedAngle(f, Vector3.forward, Vector3.up) * Mathf.Deg2Rad * yawWeight;
                return new[] { dp.x, dp.y, dp.z, tilt.x, yaw, tilt.z };
            }
            float Sq(float[] e) { float t = 0; foreach (var x in e) t += x * x; return t; }
            var random = new System.Random(7);
            float[] best = null; float bestScore = float.MaxValue;
            for (int trial = 0; trial < (name == null ? 1 : 60); trial++)
            {
                var q = (float[])seed.Clone();
                if (trial > 0) for (int j = 0; j < 6; j++) q[j] += (float)(random.NextDouble() - .5) * (trial < 30 ? 1.2f : 4f);
                var e = Error(q);
                double lambda = 1e-4;
                for (int it = 0; it < 80; it++)
                {
                    var J = new double[6, 6];
                    for (int j = 0; j < 6; j++)
                    {
                        var t = (float[])q.Clone(); t[j] += .002f;
                        var f = Error(t);
                        for (int i = 0; i < 6; i++) J[i, j] = (e[i] - f[i]) / .002;
                    }
                    var A = new double[6, 7];
                    for (int r = 0; r < 6; r++)
                    {
                        for (int c = 0; c < 6; c++) for (int k = 0; k < 6; k++) A[r, c] += J[k, r] * J[k, c];
                        A[r, r] += lambda;
                        for (int k = 0; k < 6; k++) A[r, 6] += J[k, r] * e[k];
                    }
                    for (int c = 0; c < 6; c++)
                        for (int r = 0; r < 6; r++)
                        {
                            if (r == c) continue;
                            double m = A[r, c] / A[c, c];
                            for (int k = c; k < 7; k++) A[r, k] -= m * A[c, k];
                        }
                    var next = (float[])q.Clone();
                    for (int j = 0; j < 6; j++) next[j] += Mathf.Clamp((float)(A[j, 6] / A[j, j]), -.25f, .25f);
                    var en = Error(next);
                    if (Sq(en) < Sq(e)) { q = next; e = en; lambda = System.Math.Max(1e-7, lambda * .3); }
                    else { lambda *= 5; if (lambda > 10) break; }
                    if (Sq(e) < 1e-7f) break;
                }
                float far = 0; bool limit = false;
                for (int j = 0; j < 6; j++)
                {
                    q[j] = seed[j] + Mathf.DeltaAngle(seed[j] * Mathf.Rad2Deg, q[j] * Mathf.Rad2Deg) * Mathf.Deg2Rad;
                    far += (q[j] - seed[j]) * (q[j] - seed[j]);
                    limit |= Mathf.Abs(q[j]) > 2.9f;
                }
                float score = Mathf.Sqrt(Sq(e)) + Mathf.Sqrt(far) * .02f + (limit ? 1f : 0f);
                if (score < bestScore) { bestScore = score; best = q; }
            }
            var last = Error(best);
            var d = new float[6];
            for (int j = 0; j < 6; j++) d[j] = Mathf.Round((best[j] - seed[j]) * Mathf.Rad2Deg);
            if (name != null) Debug.Log($"IK {name} error {new Vector3(last[0], last[1], last[2]).magnitude * 1000f:F2} mm, tilt {new Vector2(last[3], last[5]).magnitude / .08f * Mathf.Rad2Deg:F2} deg, yaw {last[4] / yawWeight * Mathf.Rad2Deg:F1} deg, joint delta {string.Join(",", d)}");
            return best;
        }

        static float[] Pose(List<object> rows, float t)
        {
            var lo = MiniJson.L(rows[0]); var hi = lo;
            foreach (var row in rows) { hi = MiniJson.L(row); if (MiniJson.F(hi[0]) >= t) break; lo = hi; }
            float t0 = MiniJson.F(lo[0]), a = Mathf.Clamp01((t - t0) / Mathf.Max(1e-6f, MiniJson.F(hi[0]) - t0));
            var q = new float[lo.Count - 1];
            for (int i = 0; i < q.Length; i++) q[i] = Mathf.Lerp(MiniJson.F(lo[i + 1]), MiniJson.F(hi[i + 1]), a);
            return q;
        }

        Transform Item(string name) => world.kitchen.nodes[name == "bowl1" ? "plate_slot1" : name == "bowl2" ? "plate_slot2" : name];

        // 조리 동작 시각표를 0.25초 간격의 정지 자세로 훑는다 (집기·놓기만 반영, 화면 재생 없음).
        void Sweep(Dictionary<string, object> data)
        {
            var tracks = MiniJson.D(data["tracks"]);
            var pinky = GameObject.Find("Pinky_H1").transform;
            var held = new Dictionary<string, (Transform t, Vector3 pos, Quaternion rot, Vector3 pivot)>();
            var homes = new Dictionary<Transform, (Vector3, Quaternion)>();
            var shot = new HashSet<string>();
            var unload = MiniJson.D(data["unload"]);
            foreach (bool isUnload in new[] { false, true })
            {
                var events = MiniJson.L(isUnload ? unload["events"] : data["events"]);
                float end = MiniJson.F(isUnload ? unload["end"] : data["end"]);
                int ei = 0;
                for (float time = 0; time <= end + .25f; time += .25f)
                {
                    while (ei < events.Count && MiniJson.F(MiniJson.D(events[ei])["t"]) <= time)
                    {
                        var e = MiniJson.D(events[ei++]);
                        string type = (string)e["type"];
                        float et = MiniJson.F(e["t"]);
                        if (type == "need_dock") pinky.SetPositionAndRotation(world.navNodes["D1_STOP"], Quaternion.Euler(0, -world.dockYaw["D1_STOP"], 0));
                        if (type != "attach" && type != "detach" && type != "spatula" && type != "skip") continue;
                        string rid = e.ContainsKey("rid") ? (string)e["rid"] : "robot1";
                        if (isUnload) rid = "robot3";
                        world.arms[rid].Set(Pose(isUnload ? MiniJson.L(unload["track"]) : MiniJson.L(tracks[rid]), et));
                        bool take = type == "attach" || type == "spatula" && (bool)e["close"];
                        if (take)
                        {
                            var item = Item(type == "spatula" ? "spatula" : (string)e["obj"]);
                            if (!homes.ContainsKey(item)) homes[item] = (item.position, item.rotation);
                            item.SetParent(Grip(rid), true);
                            var pad = Grip(rid).TransformPoint(new Vector3(-0.008f, 0.098f, 0f));
                            held[rid] = (item, item.localPosition, item.localRotation, item.InverseTransformPoint(pad));
                            stage = $"{(isUnload ? "unload " : "")}t={et:F1} {rid} holds {item.name}";
                            Debug.Log("CAMSHOT " + stage);
                            string key = (isUnload ? "unload_" : "") + rid + "_" + item.name;
                            if (shot.Add(key))
                            {
                                Near("hold_" + key, rid);
                                if (item.name.StartsWith("plate_slot")) GripClose("grip_" + key, rid, item);
                            }
                        }
                        else if (held.TryGetValue(rid, out var h))
                        {
                            held.Remove(rid);
                            h.t.SetParent(world.kitchen.root, true);
                            if (type == "spatula") h.t.SetPositionAndRotation(homes[h.t].Item1, homes[h.t].Item2);
                            if (type == "skip") h.t.position = new Vector3(0, -5, 0);
                            if (type == "detach" && (string)e["place"] == "slide") h.t.position = new Vector3(-.476f, .101f, .819f);   // 내려간 자리
                        }
                    }
                    if (isUnload) world.arms["robot3"].Set(Pose(MiniJson.L(unload["track"]), Mathf.Min(time, end)));
                    else foreach (var kv in tracks) world.arms[kv.Key].Set(Pose(MiniJson.L(kv.Value), Mathf.Min(time, end)));
                    foreach (var kv in held)
                    {
                        var h = kv.Value;
                        if (!h.t.name.StartsWith("plate_slot")) continue;
                        h.t.SetLocalPositionAndRotation(h.pos, h.rot);
                        var pin = h.t.TransformPoint(h.pivot);
                        h.t.rotation = Quaternion.FromToRotation(h.t.up, Vector3.up) * h.t.rotation;
                        h.t.position += pin - h.t.TransformPoint(h.pivot);
                    }
                    stage = $"{(isUnload ? "unload " : "")}t={time:F2}";
                    stepTime = time;
                    checkedPoses++;
                    foreach (var id in FryBotWristCam.Robots) Check(id);
                    if (!isUnload && Mathf.Abs(time - 89.25f) < .01f) Wide();
                }
            }
        }

        // 조리 동작 중 그리퍼 윗면이 가장 위를 향하는 자세로 실물 사진과 비슷한 각도를 찍는다.
        void CloseUps(Dictionary<string, object> data)
        {
            var arm = world.arms["robot1"];
            float[] best = arm.home; float score = -2;
            foreach (var row in MiniJson.L(MiniJson.D(data["tracks"])["robot1"]))
            {
                var l = MiniJson.L(row);
                var q = new float[l.Count - 1];
                for (int i = 0; i < q.Length; i++) q[i] = MiniJson.F(l[i + 1]);
                arm.Set(q);
                var g = Grip("robot1");
                float s = Vector3.Dot(-g.right, Vector3.up) + (g.position.y - arm.root.position.y) * 1.5f;
                if (s > score) { score = s; best = q; }
            }
            arm.Set(best);
            // 방향은 카메라 좌표 (x 좌우, y 위, z 손가락 쪽)
            View("close_side", "robot1", new Vector3(1f, .12f, -.1f), .27f, 800, 360);
            View("close_top", "robot1", new Vector3(-.12f, 1f, .22f), .28f, 800, 360);
            View("close_front", "robot1", new Vector3(.02f, .22f, 1f), .27f, 800, 360);
            arm.Set(arm.home);
        }

        void View(string name, string id, Vector3 from, float dist, int w, int h)
        {
            var root = Grip(id).Find(FryBotWristCam.NodeName);
            var look = root.TransformPoint(new Vector3(0, .012f, .045f));
            var up = Mathf.Abs(from.normalized.y) > .9f ? root.forward : root.up;
            Shot(name, look + root.TransformDirection(from.normalized) * dist, look, up, 30f, w, h);
        }

        // 잡는 중·겹침 사진: 그리퍼가 어느 쪽을 향하든 작업대 위에서 비스듬히 본다.
        void Near(string name, string id)
        {
            var look = Grip(id).Find(FryBotWristCam.NodeName).TransformPoint(new Vector3(0, .012f, .045f));
            Shot(name, look + new Vector3(1f, .9f, -.35f).normalized * .42f, look, Vector3.up, 34f, 640, 480);
        }

        // 접시를 잡은 모습 근접: 접시 높이에서 살짝 위, 손가락 옆에서 본다 (벌림 폭은 시연과 같은 접시 폭).
        void GripClose(string name, string id, Transform plate)
        {
            var grip = Grip(id);
            var mesh = grip.GetComponentInChildren<MeshFilter>().mesh;
            if (!jawRest.TryGetValue(mesh, out var rest)) jawRest[mesh] = rest = mesh.vertices;
            Widen(mesh, rest, .0352f);
            var look = plate.position + Vector3.up * .012f;
            var side = grip.right; var jaw = grip.forward;   // 카메라는 grip.right 쪽(손목 카메라 반대편)
            Shot(name + "_side", look + (side + jaw * .25f + Vector3.up * .3f).normalized * .16f, look, Vector3.up, 26f, 800, 600);
            Shot(name + "_corner", look + (side + jaw * .9f + Vector3.up * .55f).normalized * .17f, look, Vector3.up, 26f, 800, 600);
            Widen(mesh, rest, .015f);
        }

        void Wide()
        {
            Vector3 a = world.arms["robot1"].root.position, b = world.arms["robot3"].root.position;
            var look = (a + b) / 2 + Vector3.up * .10f;
            Shot("wide", look + new Vector3(1f, .75f, -.25f).normalized * 1.45f, look, Vector3.up, 38f, 1120, 1080);
        }

        void Shot(string name, Vector3 pos, Vector3 look, Vector3 up, float fov, int w, int h)
        {
            var rt = new RenderTexture(w, h, 24) { antiAliasing = 8 };
            var main = Camera.main;
            cam.CopyFrom(main);
            cam.enabled = false;
            cam.fieldOfView = fov;
            cam.nearClipPlane = .02f;
            cam.targetTexture = rt;
            cam.transform.position = pos;
            cam.transform.rotation = Quaternion.LookRotation(look - pos, up);
            // 자막 캔버스는 제외
            var canvases = FindObjectsByType<Canvas>(FindObjectsSortMode.None);
            foreach (var c in canvases) c.enabled = false;
            cam.Render();
            foreach (var c in canvases) c.enabled = true;
            RenderTexture.active = rt;
            var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
            tex.ReadPixels(new Rect(0, 0, w, h), 0, 0);
            tex.Apply(false);
            RenderTexture.active = null;
            cam.targetTexture = null;
            File.WriteAllBytes(Path.Combine(dir, name + ".png"), tex.EncodeToPNG());
            DestroyImmediate(tex); rt.Release(); DestroyImmediate(rt);
        }

        // 카메라 부품(케이블 제외)의 경계 상자를 삼각형이 지나가는지 검사
        void Check(string id)
        {
            var root = Grip(id).Find(FryBotWristCam.NodeName);
            var all = FindObjectsByType<MeshRenderer>(FindObjectsSortMode.None);
            foreach (var part in root.GetComponentsInChildren<MeshRenderer>())
            {
                if (part.name.StartsWith("cable")) continue;
                var local = part.GetComponent<MeshFilter>().sharedMesh.bounds;
                var half = local.extents - Vector3.one * .0006f;   // 맞닿음은 겹침으로 보지 않음
                foreach (var other in all)
                {
                    if (other.transform.IsChildOf(root) || !other.enabled || !part.bounds.Intersects(other.bounds)) continue;
                    var mf = other.GetComponent<MeshFilter>();
                    if (mf == null) continue;
                    if (!Crosses(part.transform, local.center, half, other.transform, mf.sharedMesh)) continue;
                    var owner = other.transform.parent != null ? other.transform.parent.name : "-";
                    if (owner == id + "_gripper" && (part.name == "wedge")) continue;   // 받침은 윗면에 붙어 있음
                    string key = $"{id} {part.name} x {other.name}@{owner}";
                    if (!hits.ContainsKey(key))
                    {
                        hits[key] = 0;
                        Debug.Log($"CAMHIT first {stage}: {key}");
                        if (shotHits.Add(id + " " + owner)) Near($"hit_{id}_{owner}_{stepTime:F0}", id);
                    }
                    hits[key]++;
                }
            }
        }

        bool Crosses(Transform box, Vector3 center, Vector3 half, Transform other, Mesh mesh)
        {
            if (!cache.TryGetValue(mesh, out var data) || mesh.name.StartsWith("gripper"))
                cache[mesh] = data = (mesh.vertices, mesh.triangles);
            var m = box.worldToLocalMatrix * other.localToWorldMatrix;
            var p = new Vector3[data.v.Length];
            for (int i = 0; i < p.Length; i++) p[i] = m.MultiplyPoint3x4(data.v[i]) - center;
            var poly = new List<Vector3>(); var next = new List<Vector3>();
            for (int i = 0; i < data.t.Length; i += 3)
            {
                Vector3 a = p[data.t[i]], b = p[data.t[i + 1]], c = p[data.t[i + 2]];
                bool outside = false;
                for (int k = 0; k < 3 && !outside; k++)
                    outside = a[k] > half[k] && b[k] > half[k] && c[k] > half[k] || a[k] < -half[k] && b[k] < -half[k] && c[k] < -half[k];
                if (outside) continue;
                poly.Clear(); poly.Add(a); poly.Add(b); poly.Add(c);
                for (int k = 0; k < 6 && poly.Count > 0; k++)     // 여섯 면으로 잘라 남는 것이 있으면 겹침
                {
                    int axis = k / 2; float sign = k % 2 == 0 ? 1 : -1;
                    next.Clear();
                    for (int j = 0; j < poly.Count; j++)
                    {
                        Vector3 u = poly[j], v = poly[(j + 1) % poly.Count];
                        float du = half[axis] - sign * u[axis], dv = half[axis] - sign * v[axis];
                        if (du >= 0) next.Add(u);
                        if (du >= 0 != dv >= 0) next.Add(Vector3.Lerp(u, v, du / (du - dv)));
                    }
                    (poly, next) = (next, poly);
                }
                if (poly.Count > 0) return true;
            }
            return false;
        }
    }
}
