// 조리·적재·하차 동작 재생 (StreamingAssets/FryBot/cook_v2.json).
// 동작 파일은 팀 녹화 동작의 뒤집개·밀기 구간과, 시연용으로 역기구학으로 만든 구간(그릇 집기·튀김 바구니·적재·하차)을 이어 붙인 것이다.
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace FryBot
{
    public partial class FryBotDirector
    {
        Dictionary<string, object> cookData;
        bool cookDone, servingStarted;
        float cookTime;
        readonly List<Transform> chicken = new List<Transform>();

        Dictionary<string, object> CookData => cookData ?? (cookData =
            MiniJson.D(MiniJson.Parse(File.ReadAllText(System.IO.Path.Combine(Application.streamingAssetsPath, "FryBot/cook_v2.json")))));

        static List<float[]> Rows(object o)
        {
            var list = new List<float[]>();
            foreach (var po in MiniJson.L(o))
            {
                var l = MiniJson.L(po);
                var a = new float[l.Count];
                for (int i = 0; i < l.Count; i++) a[i] = MiniJson.F(l[i]);
                list.Add(a);
            }
            return list;
        }

        static Vector3 Vec(object o) { var l = MiniJson.L(o); return new Vector3(MiniJson.F(l[0]), MiniJson.F(l[1]), MiniJson.F(l[2])); }

        Transform Item(string name) => name == "basket" ? world.kitchen.nodes["basket"]
            : world.kitchen.nodes[name == "bowl1" ? "plate_slot1" : "plate_slot2"];

        Transform bird;                     // 작은 통닭 한 마리
        public static readonly Vector3 RightBin = new Vector3(.111f, 0, 0);     // 왼쪽 통 → 오른쪽 통
        public static Vector3 GrabCamPos = new Vector3(-.2783f, .4053f, .4926f), GrabCamLook = new Vector3(-.56f, .08f, .33f);
        void MakeChicken()
        {
            var basket = world.kitchen.nodes["basket"];
            bird = MakeBird(basket);
            bird.localPosition = new Vector3(0, .017f, 0);
        }

        Transform MakeBird(Transform parent)
        {
            var bird = new GameObject("fried chicken").transform;
            bird.SetParent(parent, false);
            var skin = new Color(.80f, .45f, .10f);
            var dark = new Color(.66f, .33f, .06f);
            var bone = new Color(.96f, .92f, .82f);
            Part(bird, PrimitiveType.Sphere, new Vector3(0, 0, -.001f), new Vector3(.019f, .015f, .024f), skin);      // 몸통
            Part(bird, PrimitiveType.Sphere, new Vector3(0, .003f, -.006f), new Vector3(.016f, .012f, .014f), skin);  // 가슴
            foreach (float x in new[] { -1f, 1f })
            {
                // 다리: 허벅지 + 다리뼈 + 뼈 끝
                var thigh = Part(bird, PrimitiveType.Sphere, new Vector3(.0068f * x, .001f, .0085f), new Vector3(.0085f, .0085f, .013f), dark);
                thigh.localRotation = Quaternion.Euler(-28, 22 * x, 0);
                var shank = Part(bird, PrimitiveType.Capsule, new Vector3(.0083f * x, .0058f, .0150f), new Vector3(.0030f, .0038f, .0030f), bone);
                shank.localRotation = Quaternion.Euler(62, 16 * x, 0);
                Part(bird, PrimitiveType.Sphere, new Vector3(.0092f * x, .0075f, .0182f), Vector3.one * .0046f, bone);
                var wing = Part(bird, PrimitiveType.Sphere, new Vector3(.0098f * x, .0005f, -.004f), new Vector3(.005f, .008f, .014f), dark);  // 날개
                wing.localRotation = Quaternion.Euler(12, -10 * x, 18 * x);
            }
            return bird;
        }

        IEnumerator PourChicken(Vector3 target, float sec)
        {
            var bowl = Item("bowl2");
            yield return Wait(sec * .25f);
            bird.SetParent(bowl, true);
            Vector3 from = bird.position, goal = target + Vector3.up * .0095f;
            var r0 = bird.rotation;
            for (float a = 0; a < 1; a += Time.deltaTime / .55f)
            {
                bird.position = Vector3.Lerp(from, goal, a) + Vector3.up * (.02f * Mathf.Sin(Mathf.PI * a));
                bird.rotation = Quaternion.Slerp(r0, Quaternion.Euler(0, 35, 0), a);
                yield return null;
            }
            bird.SetPositionAndRotation(goal, Quaternion.Euler(0, 35, 0));
            Debug.Log($"Chicken in bowl: whole chicken on {bowl.name}");
        }

        // 로봇팔이 든 그릇은 수평을 유지한다 (손가락 사이의 잡은 점을 축으로).
        class Held { public Transform t; public Vector3 pos, pivot; public Quaternion rot; }
        readonly Dictionary<string, Held> carrying = new Dictionary<string, Held>();
        void Hold(string rid, Transform item)
        {
            var grip = world.kitchen.nodes[rid + "_gripper"];
            item.SetParent(grip, true);
            if (item.name.StartsWith("plate_slot"))
                carrying[rid] = new Held { t = item, pos = item.localPosition, rot = item.localRotation,
                    pivot = item.InverseTransformPoint(grip.TransformPoint(new Vector3(-0.008f, 0.098f, 0f))) };
        }

        void LevelCarried()
        {
            foreach (var h in carrying.Values)
            {
                h.t.SetLocalPositionAndRotation(h.pos, h.rot);
                var pin = h.t.TransformPoint(h.pivot);
                h.t.rotation = Quaternion.FromToRotation(h.t.up, Vector3.up) * h.t.rotation;
                h.t.position += pin - h.t.TransformPoint(h.pivot);
            }
        }

        void CookEvent(Dictionary<string, object> e)
        {
            string type = (string)e["type"];
            string rid = e.ContainsKey("rid") ? (string)e["rid"] : null;
            switch (type)
            {
                case "cap":
                    Caption((string)e["title"], (string)e["sub"], cookDone ? "시연 동작" : "시연 동작 · 팀 조리 동작 일부 배속 재생");
                    break;
                case "cam":
                    if (!cookDone && Mathf.Abs(MiniJson.F(e["t"]) - ChickenReturnView) < .001f)
                    {
                        ShowBasketReturnView();
                        break;
                    }
                    ResetBasketReturnView();
                    Vector3 pos = Vec(e["pos"]), look = Vec(e["look"]);
                    // 접시를 잡는 근접 컷(70.3초)은 팔이 화면을 다 가려서 가리지 않는 시점으로 바꿈
                    if (!cookDone && Mathf.Abs(MiniJson.F(e["t"]) - 65.368f) < .01f) { pos = GrabCamPos; look = GrabCamLook; }
                    camShot = () => (pos, look); camCut = true; topView = false;
                    break;
                case "jaws": props.SetJaws(rid, MiniJson.F(e["gap"])); break;
                case "attach":
                    CheckGrab(rid, (string)e["obj"]);
                    Hold(rid, Item((string)e["obj"]));
                    if ((string)e["obj"] == "bowl1" && rid == "robot1") props.lastPlate = Item("bowl1");
                    Debug.Log($"Attach {rid} {e["obj"]} t={cookTime:F1} frame {frame}");
                    break;
                case "detach":
                    var item = Item((string)e["obj"]);
                    LevelCarried(); carrying.Remove(rid);
                    item.SetParent((string)e["place"] == "tray" ? Server.m.root : world.kitchen.root, true);
                    if ((string)e["place"] == "slide") props.StartSlide(item);
                    if ((string)e["place"] == "tray") CheckOnTray(item, "placed");
                    Debug.Log($"Detach {rid} {e["obj"]} {e["place"]} at {item.position.ToString("F4")} tilt {Vector3.Angle(item.up, Vector3.up):F2} t={cookTime:F1} frame {frame}");
                    break;
                case "spatula":
                    bool close = (bool)e["close"];
                    props.Grip("robot1", close, cookTime, float.PositiveInfinity);
                    break;
                case "push_close": props.PushClose(); break;
                case "chicken_pour": StartCoroutine(PourChicken(Vec(e["target"]), MiniJson.F(e["dur"]))); break;
                case "skip":
                    var bowl = Item((string)e["obj"]);
                    carrying.Remove("robot3");
                    bowl.SetParent(world.kitchen.root, true);
                    bowl.SetPositionAndRotation(Vec(e["pos"]), Quaternion.identity);
                    break;
            }
        }

        // 접시가 단계마다 제자리에 있는지 검사. 어긋나면 로그 에러.
        readonly Dictionary<string, Vector3> traySeat = new Dictionary<string, Vector3>();
        void Fail(string msg) => Debug.LogError($"PLATE CHECK FAILED frame {frame}: {msg}");

        void CheckGrab(string rid, string name)
        {
            if (!name.StartsWith("bowl")) return;
            var item = Item(name);
            var pad = world.kitchen.nodes[rid + "_gripper"].TransformPoint(new Vector3(-0.008f, 0.098f, 0f));
            var off = pad - item.position;
            float flat = new Vector2(off.x, off.z).magnitude;
            if (flat > .006f || off.y < .004f || off.y > .024f)
                Fail($"{rid} grabs {item.name} but pad is {flat * 1000f:F1} mm aside, {off.y * 1000f:F1} mm up");
            else Debug.Log($"Plate check ok: {rid} holds {item.name} at {item.position.ToString("F3")} (parent {item.parent.name}), pad offset {flat * 1000f:F1} mm");
        }

        void CheckOnTray(Transform item, string stage)
        {
            var root = Server.m.root;
            var seat = root.InverseTransformPoint(item.position);
            var cargo = root.Find("PinkyCargo_v19");
            var inTray = cargo.InverseTransformPoint(item.position);
            if (stage == "placed") traySeat[item.name] = seat;
            bool ok = item.parent == root && traySeat.ContainsKey(item.name) && Vector3.Distance(seat, traySeat[item.name]) < .002f
                      && Mathf.Abs(inTray.x) < .045f && Mathf.Abs(inTray.z + .036f) < .025f && inTray.y > -.005f && inTray.y < .02f
                      && Vector3.Angle(item.up, Vector3.up) < 2f;
            if (ok) Debug.Log($"Plate check ok: {item.name} {stage} on tray, tray-local {inTray.ToString("F4")}");
            else Fail($"{item.name} {stage}: parent {item.parent?.name}, tray-local {inTray.ToString("F4")}, tilt {Vector3.Angle(item.up, Vector3.up):F1}");
        }

        void CheckCargo(string stage) { CheckOnTray(Item("bowl1"), stage); CheckOnTray(Item("bowl2"), stage); }

        // section: 동작 파일의 전체(조리·적재) 또는 하차 구간
        IEnumerator PlayCook()
        {
            var data = CookData;
            var tracks = new Dictionary<string, List<float[]>>();
            foreach (var kv in MiniJson.D(data["tracks"])) tracks[kv.Key] = Rows(kv.Value);
            string returnPath = Path.Combine(Application.streamingAssetsPath, "FryBot/basket_return.json");
            var basketReturn = Rows(MiniJson.Parse(File.ReadAllText(returnPath)));
            float basketReturnStart = basketReturn[0][0];
            float basketReturnEnd = basketReturn[basketReturn.Count - 1][0];
            var events = MiniJson.L(data["events"]);
            var timeline = BuildCookingTimeline(events);
            var toss = Rows(data["toss"]);
            float end = MiniJson.F(data["end"]);
            float riceStart = -1, riceFrom = 0, riceTo = 0, riceDur = 1;
            MakeChicken();
            props.FillPlate(0);              // 밥알을 웍에 담아 둠 (웍질에서 튀어 오름)
            int ei = 0;
            cookTime = 0;
            while (cookTime <= end)
            {
                foreach (var kv in tracks)
                {
                    float trackTime = CookingTrackTime(kv.Key, cookTime);
                    bool returning = kv.Key == "robot1" && trackTime >= basketReturnStart && trackTime <= basketReturnEnd;
                    world.arms[kv.Key].Set(Sample(returning ? basketReturn : kv.Value, trackTime));
                }
                bool wait = false;
                while (ei < timeline.Count && !wait)
                {
                    var (eventTime, e) = timeline[ei];
                    if (eventTime > cookTime) break;
                    string type = (string)e["type"];
                    if (type == "need_dock" && Server.at != "D1_STOP") { wait = true; break; }
                    if (type == "rice") { riceStart = MiniJson.F(e["t"]); riceFrom = MiniJson.F(e["t0"]); riceTo = MiniJson.F(e["t1"]); riceDur = MiniJson.F(e["dur"]); }
                    else if (type == "serve_mission") StartCoroutine(ServeMission(Server));
                    else CookEvent(e);
                    ei++;
                }
                if (toss.Count > 1 && cookTime >= toss[0][0] && cookTime <= toss[toss.Count - 1][0])
                    props.TossRice(Sample(toss, cookTime)[0]);
                if (riceStart >= 0 && cookTime <= riceStart + riceDur)
                {
                    float rt0 = Mathf.Lerp(riceFrom, riceTo, (cookTime - riceStart) / riceDur);
                    if (rt0 >= 37.5f) props.Pour();
                    if (rt0 <= 62f) props.FillPlate(rt0);
                }
                UpdateCookingSplit(cookTime, !wait && Server.at == "D1_STOP");
                yield return null;
                if (!wait) cookTime = AdvanceCookingTime(cookTime + Time.deltaTime);
            }
            SetCookingSplit(false);
            ResetBasketReturnView();
            cookDone = true;
            if (!props.RiceServed) Fail("rice not on plate");
            CheckCargo("loaded");
            Debug.Log("Cooking and loading done");
        }

        Pinky Server => pinkies[0];

        // 서빙 임무를 받고 픽업대로 (잠깐 핑키를 보여 준 뒤 조리 화면으로)
        IEnumerator ServeMission(Pinky p)
        {
            servingStarted = true;
            Debug.Log($"SCENE {frame} 서빙 임무 배정 | 핑키");
            Voice(p, "serve_start");
            camOverride = () => (p.Pos + new Vector3(.33f, .50f, -.52f), p.Pos + Vector3.up * .06f);
            subOverride = "FryBot Mobile이 서빙 임무를 받고 조리대로 가요"; camCut = true;
            var drive = StartCoroutine(HomeToPickup(p));
            yield return Wait(6f);
            camOverride = null; subOverride = null; camCut = true;
            yield return drive;
        }

        // 하차: 하차 구간을 재생하고, 두 번째 그릇을 들어 올리면 핑키가 떠난다.
        IEnumerator PlayUnload(System.Func<IEnumerator> leave)
        {
            var section = MiniJson.D(CookData["unload"]);
            var track = Rows(section["track"]);
            var events = MiniJson.L(section["events"]);
            float end = MiniJson.F(section["end"]), depart = MiniJson.F(section["depart"]);
            var arm = world.arms["robot3"];
            int ei = 0;
            Coroutine drive = null;
            cookTime = 0;
            while (cookTime <= end || ei < events.Count)
            {
                arm.Set(Sample(track, Mathf.Min(cookTime, end)));
                while (ei < events.Count && MiniJson.F(MiniJson.D(events[ei])["t"]) <= cookTime)
                {
                    var e = MiniJson.D(events[ei++]);
                    if (drive == null) CookEvent(e);
                }
                if (drive == null && cookTime >= depart) drive = StartCoroutine(leave());
                yield return null;
                cookTime += Time.deltaTime;
            }
            yield return drive;
        }
    }
}
