// 시연 추가 장면: 웍질, 핑키 LCD·램프, 천장 시점 자리 확인, 손님 인형, 테이블 서빙·회수
// 웍질 관절값은 팀 저장소 궤적(StreamingAssets/FryBot/wok_toss.json), 나머지는 코드 연출이다.
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;

namespace FryBot
{
    public partial class FryBotDirector
    {
        // ── 카메라·자막 임시 덮어쓰기 (웍질, 접시 밀기) ──
        System.Func<(Vector3 pos, Vector3 look)> camOverride;
        string subOverride, subSaved;
        bool subReplaced;
        Vector3 camUp = Vector3.up;

        void ApplySubOverride()
        {
            if (subOverride != null)
            {
                if (sub.text != subOverride) { subSaved = sub.text; sub.text = subOverride; }
                subReplaced = true;
            }
            else if (subReplaced) { sub.text = subSaved; subReplaced = false; }
        }

        // ── 핑키 LCD 화면과 LED 램프 ──
        // 팀 frybot_voice/expressions.py·voice_events.py 의 임무별 표를 그대로 옮김.
        // LCD 그림은 팀 frybot_voice/lcd 의 파일(StreamingAssets/FryBot/lcd).
        static readonly Color Blue = new Color(0, 0, 1f), Green = new Color(0, 1f, 0),
            Red = new Color(1f, 0, 0),
            Yellow = new Color(1f, 160f / 255f, 0), White = new Color(.96f, .96f, .96f);
        const float LedHold = 3f;           // robot_expression 의 hold_sec

        class Face
        {
            public GameObject screen;
            public Material lcd, lamp;
            public Light glow;
            public float holdUntil;
            public Color? waiting;
            public Coroutine play;
        }
        readonly Dictionary<Pinky, Face> faces = new Dictionary<Pinky, Face>();
        Texture2D[] happy;
        Texture2D followText, arriveText;

        static Texture2D LoadPng(string file)
        {
            var t = new Texture2D(2, 2, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Clamp, anisoLevel = 8 };
            t.LoadImage(File.ReadAllBytes(Path.Combine(Application.streamingAssetsPath, "FryBot/lcd/" + file)));
            return t;
        }

        // 세 대 모두 화면과 램프가 항상 켜져 있다. 임무가 없으면 흰색 램프와 표정.
        void LightPinkies()
        {
            var frames = new List<Texture2D>();
            for (int i = 1; File.Exists(Path.Combine(Application.streamingAssetsPath, $"FryBot/lcd/happy_{i:00}.png")); i++)
                frames.Add(LoadPng($"happy_{i:00}.png"));
            happy = frames.ToArray();
            followText = LoadPng("guide_follow.png");
            arriveText = LoadPng("guide_arrive.png");
            foreach (var p in pinkies) LightPinky(p);
        }

        void LightPinky(Pinky p)
        {
            var unlit = Shader.Find("Sprites/Default");
            var f = new Face { lcd = new Material(unlit) };
            f.screen = new GameObject("LCD");
            f.screen.transform.SetParent(p.m.nodes["screen_mount"], false);
            f.screen.transform.localPosition = new Vector3(0, -.0035f, .0178f);
            var mesh = new Mesh();
            float hx = .02534f, hy = .019f;         // 320×240 화면 비율
            mesh.vertices = new[] { new Vector3(hx, -hy), new Vector3(-hx, -hy), new Vector3(-hx, hy), new Vector3(hx, hy) };
            mesh.uv = new[] { new Vector2(0, 0), new Vector2(1, 0), new Vector2(1, 1), new Vector2(0, 1) };
            mesh.colors = new[] { Color.white, Color.white, Color.white, Color.white };
            mesh.triangles = new[] { 0, 1, 2, 0, 2, 3 };
            f.screen.AddComponent<MeshFilter>().sharedMesh = mesh;
            f.screen.AddComponent<MeshRenderer>().sharedMaterial = f.lcd;
            f.lcd.mainTexture = happy[0];

            var lamp = p.m.nodes["robot_lamp"];
            f.lamp = new Material(unlit);
            foreach (var r in lamp.GetComponentsInChildren<MeshRenderer>()) r.sharedMaterial = f.lamp;
            f.glow = new GameObject("lamp light").AddComponent<Light>();
            f.glow.transform.SetParent(lamp, false);
            f.glow.transform.localPosition = new Vector3(0, .094f, -.064f);
            f.glow.type = LightType.Point;
            f.glow.range = .065f;
            f.glow.intensity = 1.2f;
            f.glow.renderMode = LightRenderMode.ForcePixel;
            f.lamp.color = f.glow.color = White;
            faces[p] = f;
        }

        void Led(Pinky p, Color color)
        {
            var f = faces[p];
            f.waiting = null;
            f.holdUntil = Time.time + LedHold;
            foreach (var r in p.m.nodes["robot_lamp"].GetComponentsInChildren<MeshRenderer>())
                r.sharedMaterial = f.lamp;
            f.lamp.color = f.glow.color = color;
            f.glow.enabled = true;
            Debug.Log($"LED {ColorUtility.ToHtmlStringRGB(color)} at {Time.time:F1}");
        }

        void UpdateLeds()
        {
            foreach (var kv in faces)
                if (kv.Value.waiting.HasValue && Time.time >= kv.Value.holdUntil) Led(kv.Key, kv.Value.waiting.Value);
        }

        // 안내 이름 하나: LCD 는 바로 바꾸고, LED 는 앞 색을 3초 보인 뒤 바꾼다.
        void Voice(Pinky p, string ev)
        {
            var f = faces[p];
            var color = ev == "welcome" || ev == "guide_follow" ? Blue : ev == "guide_arrive" || ev == "serve_arrive" ? Green
                      : ev == "serve_start" || ev == "return_done" ? Yellow : White;
            Debug.Log($"Voice {ev} at {Time.time:F1}");
            if (Time.time >= f.holdUntil) Led(p, color); else f.waiting = color;
            if (f.play != null) StopCoroutine(f.play);
            f.lcd.mainTexture = happy[0];
            if (ev == "guide_follow") f.play = StartCoroutine(Screen(f, happy, followText, 0));
            else if (ev == "guide_arrive") f.play = StartCoroutine(Screen(f, null, arriveText, 2f));
            else if (ev == "serve_arrive") f.play = StartCoroutine(Screen(f, happy, null, 0));
        }

        IEnumerator Screen(Face f, Texture2D[] clip, Texture2D still, float seconds)
        {
            if (clip != null)
                for (float t = 0; t < clip.Length / 10f; t += Time.deltaTime)
                {
                    f.lcd.mainTexture = clip[Mathf.Min((int)(t * 10), clip.Length - 1)];
                    yield return null;
                }
            if (still == null) { f.lcd.mainTexture = happy[0]; yield break; }
            f.lcd.mainTexture = still;
            if (seconds > 0) { yield return Wait(seconds); f.lcd.mainTexture = happy[0]; }
        }

        // ── 핑키 외곽(몸체·트레이)과 가구·벽·다른 핑키의 간격 ──
        // 바닥에 내려다본 사각형끼리의 거리. 높이가 겹치지 않는 것은 뺀다.
        class Box { public string name; public float x0, x1, y0, y1, z0, z1; }
        List<Box> obstacles;
        List<Box> pinkyParts;              // 핑키 기준 좌표

        static Box Grow(Box b, Vector3 v)
        {
            if (b == null) return new Box { x0 = v.x, x1 = v.x, y0 = v.y, y1 = v.y, z0 = v.z, z1 = v.z };
            b.x0 = Mathf.Min(b.x0, v.x); b.x1 = Mathf.Max(b.x1, v.x);
            b.y0 = Mathf.Min(b.y0, v.y); b.y1 = Mathf.Max(b.y1, v.y);
            b.z0 = Mathf.Min(b.z0, v.z); b.z1 = Mathf.Max(b.z1, v.z);
            return b;
        }

        Box PartOf(Pinky p, bool tray)
        {
            Box box = null;
            foreach (var mf in p.m.root.GetComponentsInChildren<MeshFilter>(true))
            {
                bool cargo = false;
                for (var t = mf.transform; t != p.m.root; t = t.parent)
                {
                    if (t.name.StartsWith("plate_slot")) goto skip;
                    if (t.name.StartsWith("PinkyCargo")) cargo = true;
                }
                if (cargo != tray) continue;
                var b = mf.sharedMesh.bounds;
                for (int i = 0; i < 8; i++)
                {
                    var corner = b.center + Vector3.Scale(b.extents, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1));
                    box = Grow(box, p.m.root.InverseTransformPoint(mf.transform.TransformPoint(corner)));
                }
            skip:;
            }
            if (box != null) box.name = tray ? "tray" : "body";
            return box;
        }

        void BuildObstacles()
        {
            obstacles = new List<Box>();
            float floor = world.storeFloorY;
            // 벽 안쪽 면 (오른쪽 벽은 입구 앞에서 끝남)
            void Wall(string n, float x0, float x1, float z0, float z1) =>
                obstacles.Add(new Box { name = n, x0 = x0, x1 = x1, y0 = floor, y1 = floor + .16f, z0 = z0, z1 = z1 });
            Wall("wall-left", -1.175f, -1.163f, .909f, 2.983f);
            Wall("wall-right", -.163f, -.151f, .909f, 2.582f);
            Wall("wall-kitchen", -1.175f, -.163f, .909f, .921f);
            Wall("wall-back", -1.175f, -.163f, 2.971f, 2.983f);
            // 테이블 상판, 의자 등받이·좌판: 메시의 이어진 덩어리마다 상자 하나
            foreach (var mf in world.store.root.GetComponentsInChildren<MeshFilter>())
            {
                var mesh = mf.sharedMesh;
                string kind = mesh.name.StartsWith("store_3") ? "table" : mesh.name.StartsWith("store_5") ? "chair"
                    : mesh.name.StartsWith("store_7") ? "dock" : null;
                if (kind == null) continue;
                var v = mesh.vertices;
                var tri = mesh.triangles;
                var parent = new int[v.Length];
                int Find(int i) { while (parent[i] != i) i = parent[i] = parent[parent[i]]; return i; }
                var same = new Dictionary<Vector3Int, int>();
                for (int i = 0; i < v.Length; i++)
                {
                    parent[i] = i;
                    var key = Vector3Int.RoundToInt(v[i] * 10000f);
                    if (same.TryGetValue(key, out var j)) parent[Find(i)] = Find(j); else same[key] = i;
                }
                for (int i = 0; i < tri.Length; i += 3)
                {
                    parent[Find(tri[i])] = Find(tri[i + 1]);
                    parent[Find(tri[i + 2])] = Find(tri[i + 1]);
                }
                var groups = new Dictionary<int, Box>();
                for (int i = 0; i < v.Length; i++)
                {
                    int g = Find(i);
                    groups.TryGetValue(g, out var box);
                    groups[g] = Grow(box, mf.transform.TransformPoint(v[i]));
                }
                foreach (var box in groups.Values) { box.name = $"{kind} x{(box.x0 + box.x1) / 2:F2} z{(box.z0 + box.z1) / 2:F2}"; obstacles.Add(box); }
            }
            Debug.Log($"Clearance obstacles {obstacles.Count}");
        }

        static Vector2[] Corners(Transform root, Box b)
        {
            var list = new Vector2[4];
            Vector3[] local = { new Vector3(b.x0, 0, b.z0), new Vector3(b.x1, 0, b.z0), new Vector3(b.x1, 0, b.z1), new Vector3(b.x0, 0, b.z1) };
            for (int i = 0; i < 4; i++)
            {
                var w = root ? root.TransformPoint(local[i]) : local[i];
                list[i] = new Vector2(w.x, w.z);
            }
            return list;
        }

        // 볼록 사각형 사이 거리. 겹치면 -(겹친 깊이).
        static float Gap(Vector2[] a, Vector2[] b)
        {
            float best = float.MinValue;
            foreach (var poly in new[] { a, b })
                for (int i = 0; i < 4; i++)
                {
                    var e = poly[(i + 1) % 4] - poly[i];
                    var n = new Vector2(e.y, -e.x).normalized;
                    float a0 = float.MaxValue, a1 = float.MinValue, b0 = float.MaxValue, b1 = float.MinValue;
                    foreach (var p in a) { float d = Vector2.Dot(p, n); a0 = Mathf.Min(a0, d); a1 = Mathf.Max(a1, d); }
                    foreach (var p in b) { float d = Vector2.Dot(p, n); b0 = Mathf.Min(b0, d); b1 = Mathf.Max(b1, d); }
                    best = Mathf.Max(best, Mathf.Max(b0 - a1, a0 - b1));
                }
            if (best <= 0) return best;
            float dist = float.MaxValue;
            for (int k = 0; k < 2; k++)
            {
                var from = k == 0 ? a : b; var to = k == 0 ? b : a;
                foreach (var p in from)
                    for (int i = 0; i < 4; i++)
                    {
                        var s = to[i]; var e = to[(i + 1) % 4] - s;
                        float t = Mathf.Clamp01(Vector2.Dot(p - s, e) / e.sqrMagnitude);
                        dist = Mathf.Min(dist, Vector2.Distance(p, s + e * t));
                    }
            }
            return dist;
        }

        float Clearance(Pinky pinky, out string what)
        {
            what = "";
            if (obstacles == null) BuildObstacles();
            if (pinkyParts == null)
            {
                pinkyParts = new List<Box> { PartOf(pinkies[0], false), PartOf(pinkies[0], true) };
                foreach (var b in pinkyParts)
                    Debug.Log($"Clearance part {b.name}: x {b.x0 * 1000:F0}..{b.x1 * 1000:F0}, y {b.y0 * 1000:F0}..{b.y1 * 1000:F0}, z {b.z0 * 1000:F0}..{b.z1 * 1000:F0} mm");
            }
            float min = float.MaxValue;
            float baseY = pinky.Pos.y;
            foreach (var part in pinkyParts)
            {
                var mine = Corners(pinky.m.root, part);
                foreach (var o in obstacles)
                {
                    // 상판은 트레이보다 높아도 위에 실은 그릇이 닿으므로 3 cm 여유를 둔다.
                    if (o.y0 > baseY + part.y1 + .03f || o.y1 < baseY + part.y0) continue;
                    float g = Gap(mine, Corners(null, o));
                    if (g < min) { min = g; what = part.name + " / " + o.name; }
                }
                foreach (var other in pinkies)
                {
                    if (other == pinky) continue;
                    foreach (var theirs in pinkyParts)
                    {
                        float g = Gap(mine, Corners(other.m.root, theirs));
                        if (g < min) { min = g; what = part.name + " / " + other.m.root.name + " " + theirs.name; }
                    }
                }
            }
            return min;
        }

        // ── 손님 인형 ──
        const float SeatTop = 0.14f, Size = 1.7f;
        class Guest
        {
            public Transform root, legL, legR;
            public void Face(float yaw) => root.rotation = Quaternion.Euler(0, yaw, 0);
            public void Sit(bool sit, float facing)
            {
                // 앉으면 다리를 앞으로 접는다.
                var rot = Quaternion.Euler(sit ? -90f : 0f, 0, 0);
                legL.localRotation = legR.localRotation = rot;
                Face(facing);
            }
        }
        readonly List<Guest> party = new List<Guest>();

        Transform Part(Transform parent, PrimitiveType type, Vector3 pos, Vector3 scale, Color color)
        {
            var go = GameObject.CreatePrimitive(type);
            var col = go.GetComponent<Collider>();
            if (col) Destroy(col);
            go.transform.SetParent(parent, false);
            go.transform.localPosition = pos;
            go.transform.localScale = scale;
            go.GetComponent<Renderer>().sharedMaterial = world.Mat(color, 0f, 0.2f);
            return go.transform;
        }

        // 원점은 엉덩이. 선 자세에서 발바닥은 3 cm 아래.
        Guest MakeGuest(Color shirt, Vector3 at, float facing, bool seated)
        {
            var g = new Guest { root = new GameObject("Guest").transform };
            var skin = new Color(.95f, .76f, .6f);
            var dark = new Color(.18f, .2f, .28f);
            Part(g.root, PrimitiveType.Capsule, new Vector3(0, .022f, 0), new Vector3(.026f, .022f, .022f), shirt);
            Part(g.root, PrimitiveType.Sphere, new Vector3(0, .056f, 0), Vector3.one * .027f, skin);
            Part(g.root, PrimitiveType.Sphere, new Vector3(0, .062f, -.002f), new Vector3(.029f, .020f, .029f), dark);
            foreach (float x in new[] { -.007f, .007f })
            {
                var hip = new GameObject("leg").transform;
                hip.SetParent(g.root, false);
                hip.localPosition = new Vector3(x, .004f, 0);
                Part(hip, PrimitiveType.Capsule, new Vector3(0, -.017f, 0), new Vector3(.01f, .017f, .01f), dark);
                if (x < 0) g.legL = hip; else g.legR = hip;
            }
            g.root.position = at;
            g.root.localScale = Vector3.one * Size;
            g.Sit(seated, facing);
            return g;
        }

        Vector3 Seat(string table, int side)        // side -1: 주방 쪽 의자, +1: 반대쪽
        {
            var t = world.tables[table];
            bool four = table == "3" || table == "4";
            return new Vector3(four ? t.x + .038f : t.x, SeatTop + .004f, t.z + (four ? .0915f : .112f) * side);
        }

        void SeatOtherGuests()
        {
            MakeGuest(new Color(.25f, .5f, .85f), Seat("2", -1), 0f, true);
            MakeGuest(new Color(.55f, .35f, .75f), Seat("2", 1), 180f, true);
            MakeGuest(new Color(.3f, .65f, .4f), Seat("5", -1), 0f, true);
            // 이용 중인 테이블(2·5번)에 음식 접시. 개수·종류·위치는 고정 시드로 뽑아 녹화할 때마다 같다.
            var random = new System.Random(1223);
            ServedDishes("2", random, 3);
            ServedDishes("5", random, 2);
        }

        void ServedDishes(string table, System.Random random, int count)
        {
            // 네 칸 중에서 뽑는다. 칸 사이가 접시 폭보다 넓어 서로 닿지 않는다.
            var slots = new List<Vector2> { new Vector2(-.026f, -.036f), new Vector2(.026f, -.034f), new Vector2(-.026f, .034f), new Vector2(.026f, .036f) };
            for (int i = 0; i < count; i++)
            {
                int k = random.Next(slots.Count);
                var at = slots[k] + new Vector2((float)random.NextDouble() * .002f - .001f, (float)random.NextDouble() * .006f - .003f);
                slots.RemoveAt(k);
                ServedDish(table, at, (float)random.NextDouble() * 24f - 12f, (i + (table == "5" ? 1 : 0)) % 2 == 1);
            }
        }

        void ServedDish(string table, Vector2 at, float yaw, bool chickenDish)
        {
            var plate = Instantiate(world.kitchen.nodes["plate_slot3"].gameObject).transform;
            plate.name = "table dish " + table;
            foreach (var c in plate.GetComponentsInChildren<Collider>()) Destroy(c);
            var spot = world.tables[table] + new Vector3(at.x, .001f, at.y);
            plate.SetPositionAndRotation(spot, Quaternion.identity);
            if (chickenDish)
            {
                var chickenOn = MakeBird(plate);
                chickenOn.localPosition = new Vector3(0, .0095f, 0);
                chickenOn.localRotation = Quaternion.Euler(0, 35, 0);
            }
            else new FryBotRice(world).Update(60f, plate);
            plate.rotation = Quaternion.Euler(0, yaw, 0);
            Debug.Log($"Table dish {table} {(chickenDish ? "chicken" : "rice")} at {spot.ToString("F3")}");
        }

        IEnumerator Walk(Guest g, Vector3[] points, float speed)
        {
            float step = 0;
            foreach (var target in points)
            {
                Vector3 a = g.root.position;
                var flat = target - a; flat.y = 0;
                if (flat.sqrMagnitude > 1e-6f) g.root.rotation = Quaternion.LookRotation(flat);
                float len = flat.magnitude;
                for (float d = 0; d < len; d += speed * Time.deltaTime)
                {
                    step += speed * Time.deltaTime;
                    float swing = Mathf.Sin(step * 190f) * 28f;
                    g.legL.localRotation = Quaternion.Euler(swing, 0, 0);
                    g.legR.localRotation = Quaternion.Euler(-swing, 0, 0);
                    g.root.position = Vector3.Lerp(a, target, d / len);
                    yield return null;
                }
                g.root.position = target;
            }
            g.legL.localRotation = g.legR.localRotation = Quaternion.identity;
        }

        // 안내받은 두 손님이 2인석 양쪽 의자에 마주 앉는다.
        float StandY => world.storeFloorY + .030f * Size;
        Vector3 P(float x, float z) => new Vector3(x, StandY, z);
        static readonly Vector3 AisleFar = new Vector3(-1.02f, 0, 2.55f), AisleNear = new Vector3(-1.02f, 0, 2.31f);
        IEnumerator GuestsSit(Guest[] g)
        {
            // 주방 쪽 의자에 앉을 손님이 먼저 지나간다.
            var first = StartCoroutine(Walk(g[0], new[] { P(-.95f, 2.60f), P(AisleFar.x, AisleFar.z), P(AisleNear.x, AisleNear.z) }, .12f));
            var second = StartCoroutine(Walk(g[1], new[] { P(-.90f, 2.60f), P(AisleFar.x, AisleFar.z) }, .07f));
            yield return first;
            yield return Hop(g[0], Seat(Table, -1), 0f, true);
            yield return second;
            yield return Hop(g[1], Seat(Table, 1), 180f, true);
        }

        IEnumerator GuestsLeave(Guest[] g)
        {
            yield return Hop(g[1], P(AisleFar.x, AisleFar.z), 90f, false);
            var second = StartCoroutine(Walk(g[1], new[] { P(-.60f, 2.62f), P(-.30f, 2.70f), P(-.10f, 2.70f) }, .16f));
            yield return Hop(g[0], P(AisleNear.x, AisleNear.z), 90f, false);
            yield return Walk(g[0], new[] { P(AisleFar.x, AisleFar.z), P(-.60f, 2.62f), P(-.30f, 2.64f), P(-.10f, 2.64f) }, .2f);
            yield return second;
            foreach (var guest in g) guest.root.gameObject.SetActive(false);
        }

        IEnumerator Hop(Guest g, Vector3 to, float facing, bool sit)
        {
            var a = g.root.position;
            for (float s = 0; s < 1; s += Time.deltaTime / .7f)
            {
                g.root.position = Vector3.Lerp(a, to, Smooth(s)) + Vector3.up * (.05f * Mathf.Sin(Mathf.PI * s));
                yield return null;
            }
            g.root.position = to;
            g.Sit(sit, facing);
        }

        // ── 천장 시점 자리 점유 화면 ──
        readonly Dictionary<string, (GameObject box, Image bg, Text text)> tags = new Dictionary<string, (GameObject, Image, Text)>();
        bool topView;

        void TopView()
        {
            topView = true; camCut = true;
            var c = new Vector3(-.75f, .07f, 1.945f);       // 화면 위 = 매장 입구 쪽(+x)
            camShot = () => (c + Vector3.up * 1.95f, c);
        }

        void SetTag(string table, int people, string note = null)
        {
            if (!tags.TryGetValue(table, out var tag))
            {
                var bg = new GameObject("table tag " + table).AddComponent<Image>();
                bg.transform.SetParent(capGroup.transform, false);
                var label = MakeText(bg.transform, title.font, 25, Vector2.zero, Vector2.one, Color.white);
                label.alignment = TextAnchor.MiddleCenter;
                tags[table] = tag = (bg.gameObject, bg, label);
            }
            tag.bg.color = people == 0 ? new Color(.05f, .42f, .22f, .9f) : new Color(.72f, .3f, .08f, .9f);
            tag.text.text = $"{table}번  {(people == 0 ? "비어 있음" : $"사용 중 {people}명")}" + (note == null ? "" : "\n" + note);
            tag.box.SetActive(true);
        }

        void HideTags()
        {
            foreach (var t in tags.Values) t.box.SetActive(false);
            topView = false;
        }

        void PlaceTags()
        {
            foreach (var kv in tags)
            {
                if (!kv.Value.box.activeSelf) continue;
                if (rt != null) cam.aspect = (float)rt.width / rt.height;   // 녹화 중에는 창이 아니라 녹화 화면비 기준
                var v = cam.WorldToViewportPoint(world.tables[kv.Key]);
                var r = kv.Value.bg.rectTransform;
                r.anchorMin = r.anchorMax = new Vector2(v.x, v.y);
                r.sizeDelta = new Vector2(230, kv.Value.text.text.Contains("\n") ? 72 : 42);
                r.anchoredPosition = Vector2.zero;
            }
        }

        void AllTags(int mine)
        {
            foreach (var id in new[] { "1", "2", "3", "4", "5", "6" })
                SetTag(id, id == "2" ? 2 : id == "5" ? 1 : id == Table ? mine : 0);
        }

        // ── 팔 없이 그릇이 옮겨지는 연출 ──
        IEnumerator FlyPlate(Transform plate, System.Func<Vector3> goal, Quaternion rot, float sec)
        {
            var from = plate.position;
            var r0 = plate.rotation;
            const float high = .29f;                       // 의자 등받이와 손님 머리 위
            Vector3 up = new Vector3(from.x, high, from.z);
            Vector3 end = goal();
            Vector3 over = new Vector3(end.x, high, end.z);
            Vector3[] path = { from, up, over, end };
            float[] part = { .28f, .44f, .28f };
            for (int i = 0; i < 3; i++)
                for (float a = 0; a < 1; a += Time.deltaTime / (sec * part[i]))
                {
                    plate.position = Vector3.Lerp(path[i], path[i + 1], Smooth(a));
                    if (i == 1) plate.rotation = Quaternion.Slerp(r0, rot, Smooth(a));
                    yield return null;
                }
            plate.SetPositionAndRotation(end, rot);
        }
    }
}
