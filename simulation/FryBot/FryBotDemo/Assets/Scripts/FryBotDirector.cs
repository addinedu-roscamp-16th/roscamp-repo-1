// FryBot 시연 연출: 주문 → 볶음밥 조리(웍·뒤집개 로봇) → 접시 옮기기 → Pinky 배달
// 재생: 에디터에서 Play.  녹화: 빌드한 실행 파일에 -frybotRecord <폴더> (30fps JPG 프레임 → ffmpeg 로 영상)
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;

namespace FryBot
{
    public class Pinky
    {
        public Model m;
        public string at;
        public float wheelR = 0.028f, wheelAngle;
        public Transform carry;          // 싣고 있는 접시
        public Vector3 Pos => m.root.position;
    }

    public partial class FryBotDirector : MonoBehaviour
    {
        [Header("속도")]
        public float cookRate = 1.6f;      // 볶음밥 동작 재생 배속 (원래 100초)
        public float plateRate = 1.3f;     // 접시 옮기기 재생 배속
        public float pinkySpeed = 0.20f;   // m/s (실물보다 약간 빠르게)
        public float pinkyTurn = 140f;     // 도/초

        FryBotWorld world;
        FryBotProps props;
        Camera cam;
        Text title, sub, badge;
        CanvasGroup capGroup;
        readonly List<Pinky> pinkies = new List<Pinky>();
        string recordDir;
        int frame;
        RenderTexture rt;
        Texture2D grab;
        bool done;

        // 카메라 연출 상태
        Vector3 camPos, camLook;
        System.Func<(Vector3 pos, Vector3 look)> camShot;
        bool camCut;
        float motionT;                     // 지금 재생 중인 동작의 원래 시간
        int recordFrom, recordUntil = int.MaxValue;
        string gripTestDir;                // -frybotGripTest <dir>: 집는 순간만 근접 캡처

        void Start()
        {
            var args = System.Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == "-frybotUntilFrame") int.TryParse(args[i + 1], out recordUntil);
                if (args[i] == "-frybotFromFrame") int.TryParse(args[i + 1], out recordFrom);
                if (args[i] == "-frybotRecord") recordDir = args[i + 1];
                if (args[i] == "-frybotGripTest") gripTestDir = args[i + 1];
            }

            QualitySettings.antiAliasing = 8;
            QualitySettings.shadowDistance = 6f;
            QualitySettings.shadows = ShadowQuality.All;
            QualitySettings.shadowResolution = ShadowResolution.VeryHigh;
            Application.targetFrameRate = 60;

            world = new GameObject("FryBotWorld").AddComponent<FryBotWorld>();
            world.Load();
            props = new FryBotProps(world, this);
            SetupStage();
            SetupCaptions();
            for (int i = 0; i < 3; i++) SpawnPinky("H" + (i + 1));

            props.SetupTray(pinkies[0].m.root);
            int cookingExport = System.Array.IndexOf(args, "-exportCooking");
            if (cookingExport >= 0 && cookingExport+1 < args.Length)
            {
                exportCooking = true;
                StartCoroutine(ExportCooking(args[cookingExport+1]));
                return;
            }
            int exportIndex = System.Array.IndexOf(args, "-exportMap");
            if (exportIndex >= 0 && exportIndex + 1 < args.Length)
            {
                FryBotMap.Export(args[exportIndex + 1]);
                Application.Quit();
                return;
            }
            if (System.Array.IndexOf(args, "-map") >= 0)
            {
                capGroup.gameObject.SetActive(false);
                cam.gameObject.AddComponent<FryBotMap>();
                enabled = false;
                return;
            }
            if (!string.IsNullOrEmpty(recordDir))
            {
                Directory.CreateDirectory(recordDir);
                QualitySettings.vSyncCount = 0;
                Application.targetFrameRate = -1;
                Time.captureFramerate = 30;
                rt = new RenderTexture(1920, 1080, 24) { antiAliasing = 8 };
                grab = new Texture2D(1920, 1080, TextureFormat.RGB24, false);
            }
            if (!string.IsNullOrEmpty(gripTestDir)) StartCoroutine(GripTest());
            else StartCoroutine(Show());
        }

        // ── 무대: 조명·바닥·카메라 ──
        void SetupStage()
        {
            cam = Camera.main;
            if (cam == null) cam = new GameObject("Main Camera") { tag = "MainCamera" }.AddComponent<Camera>();
            cam.fieldOfView = 40f;
            cam.nearClipPlane = 0.02f;
            cam.farClipPlane = 50f;
            cam.clearFlags = CameraClearFlags.SolidColor;
            cam.backgroundColor = new Color(0.12f, 0.13f, 0.16f);
            cam.allowMSAA = true;

            foreach (var l in FindObjectsByType<Light>(FindObjectsSortMode.None)) Destroy(l.gameObject);
            var sun = new GameObject("Key Light").AddComponent<Light>();
            sun.type = LightType.Directional;
            sun.intensity = 1.05f;
            sun.color = new Color(1f, 0.96f, 0.9f);
            sun.shadows = LightShadows.Soft;
            sun.shadowStrength = 0.75f;
            sun.shadowBias = 0.02f;
            sun.shadowNormalBias = 0.1f;
            sun.transform.rotation = Quaternion.Euler(52f, -35f, 0f);
            var fill = new GameObject("Fill Light").AddComponent<Light>();
            fill.type = LightType.Directional;
            fill.intensity = 0.35f;
            fill.color = new Color(0.75f, 0.85f, 1f);
            fill.transform.rotation = Quaternion.Euler(35f, 150f, 0f);
            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Trilight;
            RenderSettings.ambientSkyColor = new Color(0.55f, 0.58f, 0.65f);
            RenderSettings.ambientEquatorColor = new Color(0.42f, 0.42f, 0.44f);
            RenderSettings.ambientGroundColor = new Color(0.22f, 0.2f, 0.2f);

            // 실험실 바닥 (책상 다리 아래, 장면 world z=-0.834 → Unity y)
            var floor = GameObject.CreatePrimitive(PrimitiveType.Plane);
            floor.name = "Lab Floor";
            floor.transform.position = new Vector3(-0.5f, -0.834f, 1.4f);
            floor.transform.localScale = new Vector3(1.2f, 1, 1.2f);
            floor.GetComponent<Renderer>().sharedMaterial = world.Mat(new Color(0.55f, 0.56f, 0.58f), 0f, 0.35f);
            Destroy(floor.GetComponent<Collider>());
        }

        void SetupCaptions()
        {
            var font = Resources.Load<Font>("Fonts/NanumSquareRoundB");
            var fontR = Resources.Load<Font>("Fonts/NanumSquareRoundR") ?? font;
            var cv = new GameObject("Captions").AddComponent<Canvas>();
            cv.renderMode = RenderMode.ScreenSpaceCamera;
            cv.worldCamera = cam;
            cv.planeDistance = cam.nearClipPlane + 0.005f;
            var scaler = cv.gameObject.AddComponent<CanvasScaler>();
            scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920, 1080);
            capGroup = cv.gameObject.AddComponent<CanvasGroup>();

            var bar = new GameObject("bar").AddComponent<Image>();
            bar.transform.SetParent(cv.transform, false);
            bar.color = new Color(0.05f, 0.06f, 0.08f, 0.72f);
            var br = bar.rectTransform;
            br.anchorMin = new Vector2(0.06f, 0.06f); br.anchorMax = new Vector2(0.65f, 0.2f);
            br.offsetMin = br.offsetMax = Vector2.zero;
            var accent = new GameObject("accent").AddComponent<Image>();
            accent.transform.SetParent(bar.transform, false);
            accent.color = new Color(1f, 0.62f, 0.15f);
            var ar = accent.rectTransform;
            ar.anchorMin = new Vector2(0, 0); ar.anchorMax = new Vector2(0, 1);
            ar.sizeDelta = new Vector2(10, 0); ar.anchoredPosition = new Vector2(5, 0);

            title = MakeText(bar.transform, font, 46, new Vector2(0.04f, 0.45f), new Vector2(0.98f, 0.95f), Color.white);
            sub = MakeText(bar.transform, fontR, 30, new Vector2(0.04f, 0.06f), new Vector2(0.98f, 0.48f), new Color(0.85f, 0.88f, 0.92f));
            badge = MakeText(cv.transform, font, 28, new Vector2(0.72f, 0.9f), new Vector2(0.97f, 0.97f), new Color(1f, 0.75f, 0.35f));
            badge.alignment = TextAnchor.MiddleRight;
            var panel = new GameObject("badge background").AddComponent<Image>();
            panel.transform.SetParent(cv.transform, false);
            panel.transform.SetSiblingIndex(badge.transform.GetSiblingIndex());
            panel.color = new Color(.035f, .045f, .065f, .8f);
            var rect = panel.rectTransform;
            rect.anchorMin = new Vector2(.72f, .91f);
            rect.anchorMax = new Vector2(.98f, .96f);
            rect.offsetMin = rect.offsetMax = Vector2.zero;
            badgePanel = panel.gameObject;
        }

        Text MakeText(Transform parent, Font f, int size, Vector2 a0, Vector2 a1, Color c)
        {
            var t = new GameObject("text").AddComponent<Text>();
            t.transform.SetParent(parent, false);
            t.font = f;
            t.fontSize = size;
            t.color = c;
            t.alignment = TextAnchor.MiddleLeft;
            t.horizontalOverflow = HorizontalWrapMode.Overflow;
            var r = t.rectTransform;
            r.anchorMin = a0; r.anchorMax = a1; r.offsetMin = r.offsetMax = Vector2.zero;
            var sh = t.gameObject.AddComponent<Shadow>();
            sh.effectColor = new Color(0, 0, 0, 0.6f);
            return t;
        }

        GameObject badgePanel;
        void Caption(string t, string s = "", string b = "")
        {
            title.text = t;
            sub.text = s;
            badge.text = b;
            badgePanel.SetActive(!string.IsNullOrEmpty(b));
        }

        void SpawnPinky(string home)
        {
            var p = new Pinky { m = world.BuildPinky("Pinky_" + home), at = home };
            p.m.root.position = world.navNodes[home];
            p.m.root.rotation = Quaternion.Euler(0, -world.dockYaw[home], 0);
            pinkies.Add(p);
        }

        // ── 메인 연출 ──
        IEnumerator DockServer(Pinky server, float delay)
        {
            yield return Wait(delay);
            yield return Drive(server, "D1_STOP");
        }

        IEnumerator Show()
        {
            Vector3 kitchenC = (world.arms["robot1"].root.position + world.arms["robot2"].root.position + world.arms["robot3"].root.position) / 3f;
            Vector3 storeC = Vector3.zero;
            foreach (var v in world.navNodes.Values) storeC += v;
            storeC /= world.navNodes.Count;
            Vector3 allC = (kitchenC + storeC) / 2f;

            // 0. 타이틀: 전체를 천천히 돌며
            Caption("FryBot  |  로봇 주방과 매장", "JetCobot 3대와 Pinky 3대가 함께하는 Unity 시연");
            SetOrbit(allC, 3.85f, 46f, 210f, 0f);
            yield return Wait(6f);

            // 1. 손님 안내: Pinky 2 가 입구 → 4·5번 테이블
            Caption("손님 맞이", "Pinky 2가 입구에서 손님을 4번 테이블로 안내해요");
            var guide = pinkies[1];
            StartCoroutine(GuideRoute(guide));
            SetFollow(() => guide.Pos, 0.9f, 35f, 120f);
            yield return Wait(9.5f);

            // 2. 볶음밥 조리
            var cook = Motion("fried_rice");
            float cookDur = MiniJson.F(cook["duration"]) / cookRate;
            Caption("주문 접수 → 볶음밥 조리 시작", "aab4가 웍을 움직이고 aa85가 뒤집개로 밥을 저어요", $"실제 동작 재생  ·  {cookRate:0.#}배속");
            StartCoroutine(PlayMotion(cook, cookRate));
            var server = pinkies[0];
            var docking = StartCoroutine(DockServer(server, cookDur - 14f));
            float t0 = Time.time;
            var shots = new System.Action[]
            {
                () => SetOrbit(kitchenC + new Vector3(0, 0.15f, 0), 1.25f, 30f, 160f, 6f),
                () => SetStatic(world.arms["robot2"].tool, new Vector3(0.45f, 0.35f, -0.25f), 0.05f),
                () => SetStatic(world.arms["robot1"].tool, new Vector3(-0.35f, 0.3f, -0.35f), 0.05f),
                () => SetOrbit(kitchenC, 1.6f, 62f, 90f, 5f),
                () => SetStatic(world.arms["robot2"].root, new Vector3(0.9f, 0.55f, 0.1f), 0.2f),
            };
            string[] subs =
            {
                "aab4가 웍을 움직이고 aa85가 뒤집개로 밥을 저어요",
                "웍은 로봇 손목에 직접 연결되어 있어요",
                "뒤집개 로봇은 그리퍼로 3D 프린트 뒤집개를 잡아요",
                "두 로봇이 박자를 맞춰 볶음밥을 만들어요",
                "모든 동작은 팀 젯코봇 도구로 녹화·편집한 동작 파일",
            };
            int k = 0;
            while (Time.time - t0 < cookDur)
            {
                if (k == 0)
                {
                    sub.text = "4구 받침 앞쪽의 첫 번째 접시를 집어요";
                    SetOrbit(new Vector3(-.13758f,.083f,.214f), .345f, 54f, 35f, 0);
                    yield return Wait(5.2f);
                    shots[0]();
                    sub.text = "빈 접시를 조리대에 옮겨요";
                    yield return Wait(2.8f);
                    k++;
                    continue;
                }
                if (k == 1 || k == 5)
                {
                    if (k == 1)
                    {
                        sub.text = "접시를 1구 받침에 내려놓아요";
                        SetOrbit(new Vector3(-.56716f,.078f,.32997f), .25f, 43f, 131f, 0);
                        yield return Wait(5f);
                    }
                    var focus = props.SingleHolderCenter;
                    SetOrbit(focus, .155f, 51f, 131f, 0);
                    sub.text = k == 1 ? "접시를 받침 중앙에 맞췄어요" : "볶음밥이 완성됐어요";
                    yield return Wait(3f);
                    if (k == 5)
                    {
                        shots[0]();
                        sub.text = "완성된 접시를 미끄럼틀로 옮길 준비를 해요";
                        yield return Wait(5f);
                    }
                    k++;
                    continue;
                }
                if (motionT >= 72f)
                    SetOrbit(world.kitchen.nodes["slide1"].position + new Vector3(0, 0.08f, 0.16f), 0.68f, 33f, 90f, 0f);
                else if (k == 3 || k == 4)
                    SetOrbit(new Vector3(-.552f,.085f,.354f), k == 3 ? .282f : .225f, k == 3 ? 42f : 36f, k == 3 ? 164f : 156f, 0);
                else shots[k % shots.Length]();
                sub.text = motionT >= 72f ? "완성된 접시가 미끄럼틀을 따라 내려가요" : (k == 3 || k == 4) ? "뒤집개로 볶음밥을 조금씩 접시에 담아요" : subs[k % subs.Length];
                k++;
                yield return Wait(Mathf.Min(8f, cookDur - (Time.time - t0)));
            }

            // 3. 접시 옮기기 (aa1f)
            yield return docking;
            if (!props.AtSlideEnd || server.at != "D1_STOP")
            {
                Debug.LogError("접시 또는 핑키가 이송 위치에 도착하지 않았습니다.");
                done = true;
                yield break;
            }
            Caption("완성된 볶음밥을 옮겨요", "aa1f가 미끄럼틀 끝에서 접시를 집어 Pinky에 실어요", $"접시 이송  ·  {plateRate:0.#}배속");
            var transfer = StartCoroutine(PlayMotion(Motion("plate"), plateRate));
            SetOrbit(world.kitchen.nodes["slide2"].position + new Vector3(0, 0.10f, 0.36f), 0.54f, 30f, 70f, 0f);
            yield return Wait(1.5f + 10f / plateRate);
            SetOrbit(server.Pos + new Vector3(0, 0.13f, -0.08f), 0.55f, 30f, 105f, 0f);
            yield return transfer;
            if (!props.OnPinky)
            {
                Debug.LogError("핑키 거치대에 접시가 없습니다.");
                done = true;
                yield break;
            }

            // 4. 배달
            server.carry = props.lastPlate;
            Caption("서빙 로봇 Pinky 1이 출발", "픽업대(D1_STOP)에서 4번 테이블로 배달해요", "매장 지도 test_map_v07 경로");
            SetFollow(() => server.Pos, 0.75f, 32f, 200f);
            yield return Drive(server, "A4");
            // 접시는 후면 트레이에 둔 채 도착 장면으로 마친다.
            Debug.Log("Delivery complete A4");
            Caption("배달 완료", "4번 테이블에 도착했어요");
            yield return Wait(2f);
            done = true;
        }

        // ── 집기 확인용: 그리퍼 근접 사진 ──
        IEnumerator GripTest()
        {
            Directory.CreateDirectory(gripTestDir);
            Time.captureFramerate = 30;
            var shotRt = new RenderTexture(960, 720, 24) { antiAliasing = 4 };
            var tex = new Texture2D(960, 720, TextureFormat.RGB24, false);
            var cook = Motion("fried_rice");
            float[] when = { 5.5f, 6.1f, 6.8f, 9.5f, 16.0f, 17.0f, 19.1f, 22f, 26.5f, 28.0f, 32f, 35f, 38.5f, 42.5f, 44f, 45f, 47.5f, 50f, 52.5f, 55f, 58f, 60f, 67.5f, 69f, 72f, 75f, 81f, 82.5f, 87f, 87.45f, 87.55f, 87.75f, 87.85f, 88.5f, 89.5f };
            var grip = world.kitchen.nodes["robot1_gripper"];
            var server = pinkies[0];
            var docking = StartCoroutine(Drive(server, "D1_STOP"));
            var cooking = StartCoroutine(PlayMotion(cook, 1f));
            bool transfer = false;
            int k = 0;
            camShot = null;
            while (k < when.Length)
            {
                yield return new WaitForEndOfFrame();
                if (motionT < when[k]) continue;
                Vector3 tip = grip.TransformPoint(new Vector3(-0.008f, 0.09f, 0f));
                bool sliding = !transfer && when[k] > 87.5f;
                if (sliding) tip = props.lastPlate.position;
                if (transfer && when[k] > 17) tip = props.lastPlate.position;
                string[] vn = { "side", "front" };
                Vector3[] offs = { grip.TransformDirection(Vector3.right) * 0.16f + Vector3.up * 0.05f, grip.TransformDirection(Vector3.forward) * 0.16f + Vector3.up * 0.05f };
                if (sliding || transfer)
                    offs = new[] { new Vector3(0.22f, 0.14f, 0.02f), new Vector3(0.04f, 0.16f, 0.24f) };
                if (transfer && when[k] <= 10.5f)
                    offs[1] = new Vector3(0, 0.12f, -0.16f);
                if (transfer && when[k] >= 17.5f)
                {
                    offs[0] = new Vector3(0.24f, 0.14f, -0.10f);
                    offs[1] = new Vector3(-0.15f, 0.34f, -0.18f);
                }
                if (!transfer && when[k] >= 32f && when[k] <= 75f)
                {
                    tip = world.kitchen.nodes["wok"].TransformPoint(Vector3.up * 0.018f);
                    offs = new[] { new Vector3(0.19f, 0.28f, -0.27f), new Vector3(-0.04f, 0.20f, -0.24f) };
                }
                if (!transfer && (when[k] == 22f || when[k] == 67.5f))
                {
                    tip = props.lastPlate.position;
                    offs = new[] { new Vector3(.08f,.12f,-.07f), new Vector3(0,.165f,.005f) };
                }
                if (!transfer && when[k] >= 87 && when[k] < 88)
                {
                    tip = world.kitchen.nodes["slide1"].TransformPoint(new Vector3(0, 0.10f, 0.022f));
                    offs = new[] { new Vector3(0.18f, 0.045f, 0.02f), new Vector3(0.15f, 0.15f, 0.17f) };
                }
                for (int v = 0; v < 2; v++)
                {
                    cam.transform.position = tip + offs[v];
                    cam.transform.rotation = Quaternion.LookRotation(tip - cam.transform.position, Vector3.up);
                    cam.targetTexture = shotRt;
                    cam.Render();
                    RenderTexture.active = shotRt;
                    tex.ReadPixels(new Rect(0, 0, 960, 720), 0, 0);
                    tex.Apply(false);
                    cam.targetTexture = null;
                    RenderTexture.active = null;
                    File.WriteAllBytes(Path.Combine(gripTestDir, (transfer ? "aa1f_" : "") + $"t{when[k]:000.0}_{vn[v]}.jpg"), tex.EncodeToJPG(90));
                }
                k++;
                if (!transfer && k == when.Length)
                {
                    yield return cooking;
                    yield return docking;
                    transfer = true;
                    motionT = 0;
                    k = 0;
                    when = new[] { 6f, 6.6f, 7f, 10.5f, 13f, 16.8f, 17.5f, 20f };
                    grip = world.kitchen.nodes["robot3_gripper"];
                    StartCoroutine(PlayMotion(Motion("plate"), 1f));
                }
            }
            Debug.Log("Transfer test " + props.OnPinky);
            Application.Quit();
        }

        static Vector3 CenterOf(Transform t)
        {
            var mf = t.GetComponentInChildren<MeshFilter>();
            if (mf == null) return Vector3.zero;
            var c = mf.sharedMesh.bounds.center;
            return new Vector3(c.x, mf.sharedMesh.bounds.min.y, c.z);
        }

        Dictionary<string, object> Motion(string id)
        {
            foreach (var o in world.motions) { var d = MiniJson.D(o); if ((string)d["id"] == id) return d; }
            return null;
        }

        IEnumerator Wait(float s) { float e = Time.time + s; while (Time.time < e) yield return null; }
        IEnumerator Delay(float s, System.Action a) { yield return Wait(Mathf.Max(0, s)); a(); }
        IEnumerator GuideRoute(Pinky p)
        {
            yield return Drive(p, "B5");             // 기존처럼 3번 Pinky 앞을 지나 입구까지 전진
            yield return Wait(1.5f);
            yield return Drive(p, "B4", true);       // 입구에서 손님을 향해 돌아 후진 안내
        }
        static float Smooth(float a) { a = Mathf.Clamp01(a); return a * a * (3 - 2 * a); }

        IEnumerator PlayMotion(Dictionary<string, object> m, float rate)
        {
            var tracks = new Dictionary<Arm, List<float[]>>();
            foreach (var kv in MiniJson.D(m["tracks"]))
            {
                var pts = new List<float[]>();
                foreach (var po in MiniJson.L(kv.Value))
                {
                    var l = MiniJson.L(po);
                    var a = new float[l.Count];
                    for (int i = 0; i < l.Count; i++) a[i] = MiniJson.F(l[i]);
                    pts.Add(a);
                }
                tracks[world.arms[kv.Key]] = pts;
            }
            // 그리퍼·볶음밥 이벤트 (원래 동작 시간 기준)
            var evs = new List<(float t, System.Action<float> act)>();
            if (m.ContainsKey("gripper"))
                foreach (var kv in MiniJson.D(m["gripper"]))
                {
                    string rid = kv.Key;
                    var g = MiniJson.L(kv.Value);
                    for (int i = 0; i < g.Count; i++)
                    {
                        var e = MiniJson.L(g[i]);
                        float te = MiniJson.F(e[0]);
                        bool close = MiniJson.F(e[1]) < 50f;
                        float nextClose = float.PositiveInfinity;
                        for (int j = i + 1; j < g.Count; j++)
                        {
                            var e2 = MiniJson.L(g[j]);
                            if (MiniJson.F(e2[1]) < 50f) { nextClose = MiniJson.F(e2[0]) - te; break; }
                        }
                        evs.Add((te, tt => props.Grip(rid, close, tt, nextClose)));
                    }
                }
            if (m.ContainsKey("events"))
                foreach (var eo in MiniJson.L(m["events"]))
                {
                    var e = MiniJson.D(eo);
                    if ((string)e["type"] == "pour") evs.Add((MiniJson.F(e["t"]), tt => props.Pour()));
                }
            evs.Sort((a, b) => a.t.CompareTo(b.t));
            int ei = 0;

            bool cooking = (string)m["id"] == "fried_rice";
            // 대기 후 녹화값만 시간에 따라 보간한다. 배치 보정은 AlignKitchen에서 한 번만 한다.
            yield return Wait(1.5f);
            float dur = MiniJson.F(m["duration"]);
            float t = 0;
            while (t <= dur)
            {
                foreach (var kv in tracks) kv.Key.Set(Sample(kv.Value, t));
                if (!exportCooking && cooking && t <= 62f) props.FillPlate(t);
                motionT = t;
                while (ei < evs.Count && evs[ei].t <= t) { evs[ei].act(evs[ei].t); ei++; }
                yield return null;
                t += Time.deltaTime * rate;
            }
            foreach (var kv in tracks) kv.Key.Set(Sample(kv.Value, dur));
            while (ei < evs.Count) { evs[ei].act(evs[ei].t); ei++; }
        }

        static float[] Sample(List<float[]> pts, float t)
        {
            int lo = 0, hi = pts.Count - 1;
            if (t <= pts[0][0]) return Tail(pts[0]);
            if (t >= pts[hi][0]) return Tail(pts[hi]);
            while (hi - lo > 1) { int mid = (lo + hi) / 2; if (pts[mid][0] <= t) lo = mid; else hi = mid; }
            float a = (t - pts[lo][0]) / Mathf.Max(1e-6f, pts[hi][0] - pts[lo][0]);
            var o = new float[pts[lo].Length - 1];
            for (int i = 0; i < o.Length; i++) o[i] = Mathf.Lerp(pts[lo][i + 1], pts[hi][i + 1], a);
            return o;
        }

        static float[] Tail(float[] p) { var o = new float[p.Length - 1]; System.Array.Copy(p, 1, o, 0, o.Length); return o; }

        // Pinky: 노드 그래프 최단 경로로 이동. 손님 안내 중에는 손님을 향한 채 후진한다.
        IEnumerator Drive(Pinky p, string to, bool reverse = false)
        {
            if (p.at == to) yield break;
            var path = world.FindPath(p.at, to);
            for (int i = 1; i < path.Count; i++)
            {
                Vector3 a = p.Pos, b = world.navNodes[path[i]];
                bool dock = world.dockYaw.ContainsKey(path[i]);
                Vector3 dirv = (b - a); dirv.y = 0;
                float yaw = Mathf.Atan2(dirv.x, dirv.z) * Mathf.Rad2Deg;
                float sign = 1f;
                if (reverse)
                {
                    yaw += 180f;
                    sign = -1f;
                }
                else if (dock && i == path.Count - 1)
                {
                    yaw = -world.dockYaw[path[i]];
                    if (Vector3.Dot(Quaternion.Euler(0, yaw, 0) * Vector3.forward, dirv) < 0) sign = -1f;   // 후진 도킹
                }
                yield return Turn(p, yaw);
                float len = dirv.magnitude, d = 0;
                while (d < len)
                {
                    float v = pinkySpeed * Mathf.Clamp01(Mathf.Min(d + 0.02f, len - d + 0.02f) / 0.06f + 0.15f);
                    float step = Mathf.Min(v * Time.deltaTime, len - d);
                    d += step;
                    p.m.root.position = Vector3.Lerp(a, b, d / len);
                    SpinWheels(p, sign * step);
                    yield return null;
                }
                p.at = path[i];
            }
            if (world.dockYaw.ContainsKey(to)) yield return Turn(p, -world.dockYaw[to]);
        }

        IEnumerator Turn(Pinky p, float yaw)
        {
            float cur = p.m.root.eulerAngles.y;
            while (Mathf.Abs(Mathf.DeltaAngle(cur, yaw)) > 0.5f)
            {
                float nxt = Mathf.MoveTowardsAngle(cur, yaw, pinkyTurn * Time.deltaTime);
                SpinWheels(p, 0, Mathf.DeltaAngle(cur, nxt) * Mathf.Deg2Rad * 0.04f);
                cur = nxt;
                p.m.root.rotation = Quaternion.Euler(0, cur, 0);
                yield return null;
            }
            p.m.root.rotation = Quaternion.Euler(0, yaw, 0);
        }

        void SpinWheels(Pinky p, float dist, float turn = 0)
        {
            if (p.m.joints.TryGetValue("l_wheel_joint", out var l)) l.Set(l.angle + (dist - turn) / p.wheelR);
            if (p.m.joints.TryGetValue("r_wheel_joint", out var r)) r.Set(r.angle + (dist + turn) / p.wheelR);
        }

        // ── 카메라 ──
        void SetOrbit(Vector3 c, float dist, float pitch, float yaw0, float degPerSec)
        {
            camCut = true;
            float t0 = Time.time;
            camShot = () =>
            {
                float yaw = yaw0 * Mathf.Deg2Rad;   // 회전 없이 고정 (빙빙 돌면 정신없음)
                float pr = pitch * Mathf.Deg2Rad;
                var off = new Vector3(Mathf.Sin(yaw) * Mathf.Cos(pr), Mathf.Sin(pr), Mathf.Cos(yaw) * Mathf.Cos(pr)) * dist;
                return (c + off, c);
            };
        }

        void SetStatic(Transform target, Vector3 offset, float drift)
        {
            camCut = true;
            float t0 = Time.time;
            camShot = () =>
            {
                var c = target.position;
                var o = offset;   // 흔들림 없이 고정
                return (c + o, c);
            };
        }

        void SetFollow(System.Func<Vector3> target, float dist, float pitch, float yaw)
        {
            float t0 = Time.time;
            camShot = () =>
            {
                var c = target() + Vector3.up * 0.05f;
                float y = yaw * Mathf.Deg2Rad, pr = pitch * Mathf.Deg2Rad;
                return (c + new Vector3(Mathf.Sin(y) * Mathf.Cos(pr), Mathf.Sin(pr), Mathf.Cos(y) * Mathf.Cos(pr)) * dist, c);
            };
        }

        void LateUpdate()
        {
            if (camShot == null) return;
            var (pos, look) = camShot();
            float k = 1f - Mathf.Exp(-Time.deltaTime * 2.2f);     // 부드럽게 따라감 (컷 대신 이동)
            if (camPos == Vector3.zero || camCut) { camPos = pos; camLook = look; camCut = false; }
            camPos = Vector3.Lerp(camPos, pos, k);
            camLook = Vector3.Lerp(camLook, look, k);
            cam.transform.position = camPos;
            cam.transform.rotation = Quaternion.LookRotation(camLook - camPos, Vector3.up);
            if (rt != null) StartCoroutine(Capture());
#if UNITY_EDITOR
            else if (done) UnityEditor.EditorApplication.isPlaying = false;
#endif
        }

        IEnumerator Capture()
        {
            yield return new WaitForEndOfFrame();
            if (frame < recordFrom && !done) { ++frame; yield break; }
            var prev = cam.targetTexture;
            cam.targetTexture = rt;
            cam.Render();
            RenderTexture.active = rt;
            grab.ReadPixels(new Rect(0, 0, 1920, 1080), 0, 0);
            grab.Apply(false);
            cam.targetTexture = prev;
            RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(recordDir, $"f{frame++:D05}.jpg"), grab.EncodeToJPG(92));
            if (done || frame >= recordUntil) Application.Quit();
        }
    }
}
