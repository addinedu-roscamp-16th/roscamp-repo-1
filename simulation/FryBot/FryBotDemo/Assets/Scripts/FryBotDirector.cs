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
        System.Collections.Generic.HashSet<int> stills;   // -frybotStills "a,b-c/step" 로 지정한 프레임만 저장
        int checkStep;                     // 겹침 검사 실행 (FryBotCheck)

        void Start()
        {
            var args = System.Environment.GetCommandLineArgs();
            for (int i = 0; i < args.Length - 1; i++)
            {
                if (args[i] == "-frybotUntilFrame") int.TryParse(args[i + 1], out recordUntil);
                if (args[i] == "-frybotFromFrame") int.TryParse(args[i + 1], out recordFrom);
                if (args[i] == "-frybotRecord") recordDir = args[i + 1];
                if (args[i] == "-frybotCheck") int.TryParse(args[i + 1], out checkStep);
                if (args[i] == "-frybotStills")
                {
                    stills = new System.Collections.Generic.HashSet<int>();
                    foreach (var part in args[i + 1].Split(','))
                    {
                        var st = part.Split('/'); var ab = st[0].Split('-');
                        int lo = int.Parse(ab[0]), hi = ab.Length > 1 ? int.Parse(ab[1]) : lo, step = st.Length > 1 ? int.Parse(st[1]) : 1;
                        for (int f = lo; f <= hi; f += step) stills.Add(f);
                    }
                }
            }

            QualitySettings.antiAliasing = 8;
            QualitySettings.shadowDistance = 6f;
            QualitySettings.shadows = ShadowQuality.All;
            QualitySettings.shadowResolution = ShadowResolution.VeryHigh;
            Application.targetFrameRate = 60;

            world = new GameObject("FryBotWorld").AddComponent<FryBotWorld>();
            world.Load();
            props = new FryBotProps(world, this);
            FryBotWristCam.Attach(world);
            SetupStage();
            SetupCaptions();
            UseMapV08();
            // 충전대 블록(파란 막대): 두께를 절반(40 → 20 mm)으로 줄이고 벽(z 2.971)에 붙임
            foreach (var mf in world.store.root.GetComponentsInChildren<MeshFilter>())
            {
                if (!mf.sharedMesh.name.StartsWith("store_7")) continue;
                var r = mf.GetComponent<Renderer>();
                float before = r.bounds.size.z;
                mf.transform.localScale = Vector3.Scale(mf.transform.localScale, new Vector3(1, 1, .5f));
                mf.transform.position += Vector3.forward * (2.971f - r.bounds.max.z);
                Debug.Log($"Dock block depth {before * 1000f:F0} -> {r.bounds.size.z * 1000f:F0} mm, front z {r.bounds.min.z:F3}, parked body front z {world.navNodes["H1"].z + .042f:F3}");
            }
            for (int i = 0; i < 3; i++) SpawnPinky("H" + (i + 1));

            foreach (var p in pinkies) props.SetupTray(p.m.root);
            LightPinkies();
            WallMarkers();
            int dumpIndex = System.Array.IndexOf(args, "-frybotDump");
            if (dumpIndex >= 0 && dumpIndex + 1 < args.Length)
            {
                pinkies[0].m.root.position = world.navNodes["D1_STOP"];
                pinkies[0].m.root.rotation = Quaternion.Euler(0, PickYaw, 0);
                FryBotDump.Write(args[dumpIndex + 1], world.kitchen.root, pinkies[0].m.root);
                Application.Quit();
                enabled = false;
                return;
            }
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
            if (checkStep > 0) { Time.captureFramerate = 30; QualitySettings.vSyncCount = 0; Application.targetFrameRate = -1; }
            StartCoroutine(Show());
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
            Debug.Log($"SCENE {frame} {t} | {s}");
            title.text = t;
            sub.text = s;
            badge.text = b;
            badgePanel.SetActive(!string.IsNullOrEmpty(b));
        }

        void SpawnPinky(string home)
        {
            world.dockYaw[home] = 0f;          // 충전대는 벽(마커)을 정면으로 보고 주차
            var p = new Pinky { m = world.BuildPinky("Pinky_" + home), at = home };
            p.m.root.position = world.navNodes[home];
            p.m.root.rotation = Quaternion.Euler(0, -world.dockYaw[home], 0);
            pinkies.Add(p);
        }

        // ── 메인 연출 ──
        const string Table = "6";          // 비어 있는 2인석 (팀 지도 설정의 seats = 2, 장면의 의자 2개)

        IEnumerator Show()
        {
            Vector3 kitchenC = (world.arms["robot1"].root.position + world.arms["robot2"].root.position + world.arms["robot3"].root.position) / 3f;
            Vector3 storeC = Vector3.zero;
            foreach (var v in world.navNodes.Values) storeC += v;
            storeC /= world.navNodes.Count;
            Vector3 allC = (kitchenC + storeC) / 2f;

            // 0. 타이틀
            Caption("FryBot  |  로봇 주방과 매장", "FryBot Arm(A) / FryBot Arm(B) / Serving Arm과 FryBot Mobile 3대");
            SetOrbit(allC, 3.85f, 46f, 210f, 0f);
            yield return Wait(4f);
            SetOrbit(new Vector3(-.675f, .11f, 2.82f), .80f, 30f, 180f, 0f);
            yield return Wait(2.5f);

            // 1. 자리 확인
            SeatOtherGuests();
            var guests = new[]
            {
                MakeGuest(new Color(.88f, .25f, .22f), P(-.085f, 2.72f), 260f, false),
                MakeGuest(new Color(.95f, .72f, .2f), P(-.085f, 2.64f), 265f, false),
            };
            var guide = pinkies[0];
            TopView();
            Caption("자리 확인", "천장 카메라로 테이블의 착석 인원을 보고 빈자리를 확인해요", "시연 연출 · 천장 시점");
            AllTags(0);
            yield return Wait(3f);
            SetTag(Table, 0, "▶ 안내할 테이블 배정");
            sub.text = $"손님 두 분께 비어 있는 2인석 {Table}번 테이블을 배정하고, FryBot Mobile에게 안내 임무를 줘요";
            Voice(guide, "welcome");                       // GUIDE/ASSIGNED
            yield return Wait(3.5f);
            HideTags();

            // 2. 손님 안내: 후진으로 출차해 손님을 맞고, 전면 LCD 를 손님에게 보이며 후진으로 안내
            Caption("손님 맞이", "FryBot Mobile이 손님 두 분을 맞으러 가요");
            SetFollow(() => guide.Pos, 0.85f, 40f, 180f);
            yield return GuideOut(guide);
            foreach (var g in guests) g.Face(270f);
            Caption("손님 맞이", "전면 LCD의 안내 문구를 손님에게 보여 줘요");
            SetFollow(() => guide.Pos + Vector3.up * .03f, .40f, 30f, 62f);
            Voice(guide, "guide_follow");                  // GUIDE/AT_START
            yield return Wait(4.2f);                       // 표정 3.4초 + 문구가 보인 뒤 0.8초, 문구는 출발하면서도 유지
            Caption("자리로 안내", $"FryBot Mobile이 손님을 보며 후진해 {Table}번 테이블로 안내해요");
            SetOrbit(new Vector3(-.66f, .10f, 2.46f), 1.25f, 50f, 150f, 0f);
            var w1 = StartCoroutine(Walk(guests[0], new[] { P(-.19f, 2.60f), P(-.74f, 2.60f) }, .085f));
            var w2 = StartCoroutine(Walk(guests[1], new[] { P(-.15f, 2.62f), P(-.66f, 2.60f) }, .085f));
            yield return Go(guide, true, .08f, "C3", "A5");
            // 모퉁이에서 잠깐(약 0.9초) 기다렸다가 돌기. 손님은 계속 따라 걷는다.
            float corner = Time.time;
            yield return Wait(.75f);
            Debug.Log($"Guide corner wait {Time.time - corner + .15f:F2} s, guest distances {Vector3.Distance(guests[0].root.position, guide.Pos):F2} / {Vector3.Distance(guests[1].root.position, guide.Pos):F2} m");
            yield return Go(guide, true, .08f, "A4");
            yield return w1; yield return w2;
            Voice(guide, "guide_arrive");                  // GUIDE/ARRIVED
            SetOrbit(new Vector3(-.99f, .13f, 2.42f), .80f, 40f, 72f, 0f);
            yield return Wait(2.5f);
            yield return GuestsSit(guests);
            yield return Wait(.8f);

            // 3. 안내를 마치면 충전대로, 착석 뒤 점유 갱신
            Caption("안내 끝 · 충전대로 복귀", "안내를 마친 FryBot Mobile는 충전대로 돌아가요");
            SetFollow(() => guide.Pos, 0.85f, 44f, 130f);
            var home = StartCoroutine(HomeFromTable(guide));
            yield return Wait(3.5f);
            TopView();
            Caption("착석 확인", $"착석 인원이 갱신되면 {Table}번 테이블은 이용 중이 돼요", "시연 연출 · 천장 시점");
            AllTags(0);
            yield return Wait(1f);
            SetTag(Table, 2, "착석 확인 → 이용 중");
            yield return Wait(3f);
            yield return home;
            HideTags();
            SetOrbit(new Vector3(-.55f, .11f, 2.80f), .62f, 28f, 180f, 0f);
            yield return Wait(1.5f);

            // 4. 조리 → 적재 (동작 파일 재생, 서빙 임무는 중간에 핑키에게)
            var server = Server;
            yield return PlayCook();
            while (server.at != "D1_STOP") yield return null;
            var bowls = new[] { Item("bowl1"), Item("bowl2") };

            // 5. 배달
            Caption("서빙 출발", $"FryBot Mobile이 볶음밥과 치킨을 싣고 {Table}번 테이블로 가요");
            SetFollow(() => server.Pos, 0.80f, 38f, 130f);
            yield return Wait(1f);
            CheckCargo("at departure");
            yield return PickupToTable(server);
            CheckCargo("at table");
            Debug.Log("Delivery complete A4");
            Caption("배달 완료", $"{Table}번 테이블에 도착했어요");
            SetOrbit(server.Pos + Vector3.up * .09f, .46f, 34f, 62f, 0f);
            Voice(server, "serve_arrive");                 // SERVE/DELIVERED
            yield return Wait(3.6f);

            // 6. 서빙 (테이블에는 팔이 없어 그릇이 옮겨지는 연출)
            var seats = new Vector3[2];
            var places = new[] { world.tables[Table] + new Vector3(0, .001f, -.036f), world.tables[Table] + new Vector3(0, .001f, .036f) };
            for (int i = 0; i < 2; i++) seats[i] = server.m.root.InverseTransformPoint(bowls[i].position);
            Caption("테이블에 서빙", "그릇이 트레이에서 테이블로 옮겨져요", "시연 연출 · 팔 없음");
            SetOrbit(new Vector3(-1.02f, .21f, 2.34f), .76f, 46f, 68f, 0f);
            yield return Wait(1f);
            for (int i = 0; i < 2; i++)
            {
                bowls[i].SetParent(null, true);
                yield return FlyPlate(bowls[i], () => places[i], FryBotProps.Square(Quaternion.identity, bowls[i].forward), 2.2f);
                Debug.Log($"Bowl on table {Table} {bowls[i].position.ToString("F3")}");
            }
            yield return Wait(1f);

            Caption("서빙 끝 · 충전대로 복귀", "FryBot Mobile이 곧게 빠져나가 충전대로 가요");
            SetFollow(() => server.Pos, 0.85f, 44f, 130f);
            var back = StartCoroutine(HomeFromTable(server));
            yield return Wait(4f);

            // 7. 식사
            Caption("식사 시간", "손님 두 분이 볶음밥과 치킨을 맛있게 먹어요", "시연 연출 · 시간 건너뜀");
            SetOrbit(new Vector3(-1.10f, .185f, 2.42f), .42f, 44f, 100f, 0f);
            yield return Wait(1f);
            StartCoroutine(EatChicken(3f));
            yield return props.EatRice(3f);
            yield return Wait(.8f);
            yield return back;
            Caption("식사 끝", "손님들이 자리에서 일어나 나가요");
            SetOrbit(new Vector3(-.75f, .12f, 2.50f), 1.15f, 46f, 140f, 0f);
            yield return GuestsLeave(guests);

            // 8. 사람 없음 확인 → 회수 임무
            TopView();
            Caption("회수 전 자리 확인", $"천장 카메라에서 {Table}번 테이블에 사람이 없는 것을 확인해요", "시연 연출 · 천장 시점");
            AllTags(2);
            yield return Wait(1.2f);
            SetTag(Table, 0, "사람 없음 확인");
            yield return Wait(2f);
            Caption("회수 임무 배정", "충전대에서 기다리던 FryBot Mobile이 그릇 회수 임무를 받았어요", "시연 연출 · 천장 시점");
            yield return Wait(3f);
            HideTags();

            // 9. 회수
            Caption("그릇 회수 출발", $"FryBot Mobile이 {Table}번 테이블로 그릇을 가지러 가요");
            SetFollow(() => server.Pos, 0.85f, 44f, 130f);
            yield return HomeToTable(server);
            Caption("그릇 회수", "빈 그릇을 FryBot Mobile의 트레이에 담아요", "시연 연출 · 팔 없음");
            SetOrbit(new Vector3(-1.01f, .21f, 2.43f), .78f, 46f, 72f, 0f);
            yield return Wait(.8f);
            for (int i = 0; i < 2; i++)
            {
                var goal = server.m.root.TransformPoint(seats[i]);      // 첫 번째, 두 번째 적재칸
                yield return FlyPlate(bowls[i], () => goal, FryBotProps.Square(server.m.root.rotation, bowls[i].forward), 2.2f);
                bowls[i].SetParent(server.m.root, true);
                Debug.Log("Bowl back on Pinky " + bowls[i].name);
            }
            Voice(server, "return_done");                  // COLLECT/COLLECTED
            yield return Wait(1f);
            Caption("조리대로", "FryBot Mobile이 그릇을 싣고 조리대로 돌아가요");
            SetFollow(() => server.Pos, 0.80f, 38f, 130f);
            int leg = frame;
            yield return TableToPickup(server);
            // 후진을 없애 짧아진 만큼 도착한 자리에서 기다려 전체 길이를 유지 (v4: 이 구간 332 프레임)
            while (rt != null && frame < leg + 332) yield return null;
            for (int i = 0; i < 2; i++) Debug.Log($"Return complete, bowl on tray {bowls[i].parent == server.m.root} {server.m.root.InverseTransformPoint(bowls[i].position).ToString("F4")}");

            // 10. 그릇 내리기: 집어 드는 모습만 보여 주고 핑키가 복귀
            yield return PlayUnload(() => Leave(server));
            Debug.Log($"Drive check: heading error max {headingWorst:F2} deg, position drift while turning {turnDrift * 1000f:F2} mm");
            Caption("임무 완료", "FryBot Mobile이 충전대에서 다음 임무를 기다려요");
            SetOrbit(new Vector3(-.675f, .11f, 2.82f), .80f, 30f, 180f, 0f);
            yield return Wait(2.5f);
            yield return YieldScene();
            yield return PersonStopScene();
            yield return ThreeMissions();
            Debug.Log($"Drive check (all): heading error max {headingWorst:F2} deg, position drift while turning {turnDrift * 1000f:F2} mm");
            done = true;
        }

        // 통로에서 마주치면: 비켜 줄 핑키가 중앙 틈에 곧게 들어가 기다리고, 지나간 뒤 그대로 곧게 후진해 나온다.
        IEnumerator YieldScene()
        {
            // 팀 코드 방식(fleet_core _make_way/_retreat, main 1d080ee): 쉬던 로봇이
            // 옆 노드(C2)로 비키고, 상대가 지나가면 원래 노드(B3)로 돌아옴
            Pinky mine = pinkies[0], other = pinkies[1];
            mine.m.root.SetPositionAndRotation(world.navNodes["B3"], Quaternion.identity);
            other.m.root.SetPositionAndRotation(world.navNodes["B5"], Quaternion.Euler(0, 180f, 0));
            Led(mine, White); Led(other, Yellow);
            Caption("길 양보", "서빙 FryBot Mobile이 지나가야 해서, 쉬던 FryBot Mobile이 옆 통로 자리로 빠져 기다려요", "시연 연출");
            SetOrbit(new Vector3(-.60f, .06f, 1.96f), 1.45f, 62f, 90f, 0f);
            var pass = StartCoroutine(After(1.5f, Go(other, false, .09f, "B1")));
            yield return Go(mine, false, .09f, "C2");
            while (other.Pos.z > world.navNodes["B2"].z) yield return null;
            sub.text = "지나가면 원래 자리로 돌아와요";
            Debug.Log($"Yield wait done at {Time.time:F1}");
            yield return Go(mine, false, .09f, "B3");
            yield return pass;
            yield return Wait(.8f);
        }

        // 사람이 앞을 지나가면: 멈춰서 기다렸다가 지나간 뒤 출발
        IEnumerator PersonStopScene()
        {
            Pinky p = pinkies[2];
            var home = (pos: p.Pos, rot: p.m.root.rotation);
            pinkies[0].m.root.gameObject.SetActive(false);   // 손님이 지나갈 가운데 통로를 비움(이 장면에서만)
            float line = 2.0f, aisle = world.navNodes["A2"].x;
            p.m.root.SetPositionAndRotation(world.navNodes["A2"], Quaternion.identity);
            world.navNodes["A_WAIT"] = new Vector3(aisle, world.navNodes["A2"].y, line - .24f);
            // 손님은 통로를 따라 걸어오다가 매장 가운데(가구 사이 틈)로 꺾어 감
            var guest = MakeGuest(new Color(.9f, .45f, .6f), P(aisle, line + .28f), 180f, false);
            Led(p, Yellow);
            Caption("사람 앞에서 정지", "사람이 가까우면 FryBot Mobile이 멈춰서 기다려요", "시연 연출");
            SetOrbit(new Vector3(-.90f, .08f, 1.95f), .95f, 48f, 35f, 0f);
            yield return Wait(.6f);
            var walk = StartCoroutine(After(.8f, Walk(guest, new[] { P(aisle, line), P(-.66f, line), P(-.25f, line) }, .10f)));
            yield return Go(p, false, .09f, "A_WAIT");
            Led(p, Red);
            Debug.Log($"Person stop: distance {Vector2.Distance(new Vector2(p.Pos.x, p.Pos.z), new Vector2(guest.root.position.x, guest.root.position.z)):F3} m at {Time.time:F1}");
            while (guest.root.position.x < aisle + .13f) yield return null;
            Led(p, Yellow);
            sub.text = "사람이 지나가면 다시 출발해요";
            yield return Wait(.4f);
            yield return Go(p, false, .10f, "A4");
            yield return walk;
            yield return Wait(.6f);
            guest.root.gameObject.SetActive(false);
            pinkies[0].m.root.gameObject.SetActive(true);
            p.m.root.SetPositionAndRotation(home.pos, home.rot);
            foreach (var other in pinkies) { Led(other, White); faces[other].holdUntil = 0; }   // 다음 장면의 색이 바로 바뀌게
        }

        IEnumerator After(float delay, IEnumerator then)
        {
            yield return Wait(delay);
            yield return then;
        }

        // 다른 때의 장면: 핑키 세 대가 각자 임무를 수행 (서로 다른 통로)
        IEnumerator ThreeMissions()
        {
            Pinky p1 = pinkies[0], p2 = pinkies[1], p3 = pinkies[2];
            p1.m.root.SetPositionAndRotation(world.navNodes["B4"], Quaternion.identity);
            p2.m.root.SetPositionAndRotation(world.navNodes["D1_STOP"], Quaternion.Euler(0, PickYaw, 0));
            var walker = MakeGuest(new Color(.2f, .7f, .7f), P(-.438f, 2.56f), 180f, false);
            // 핑키 2 의 적재함에 그릇 두 개 (서빙)
            var cargo = p2.m.root.Find("PinkyCargo_v19");
            var mine = pinkies[0].m.root.Find("PinkyCargo_v19/PlateSeat");
            for (int i = 0; i < 2; i++)
            {
                var copy = Instantiate(Item(i == 0 ? "bowl1" : "bowl2").gameObject, cargo);
                copy.transform.localPosition = mine.localPosition + new Vector3(.053f * i, 0, 0);
                copy.transform.localRotation = Quaternion.identity;
                copy.transform.localScale = Vector3.one;
                copy.SetActive(true);
                foreach (Transform food in copy.transform)      // 새 주문의 음식
                {
                    food.gameObject.SetActive(true);
                    if (food.name == "Fried rice" || food.name.StartsWith("fried chicken")) food.localScale = Vector3.one;
                }
            }
            Caption("FryBot Mobile 3대가 각자 임무 수행", "FryBot Mobile 1 손님 안내 · FryBot Mobile 2 서빙 · FryBot Mobile 3 그릇 회수", "시연 연출 · 다른 시점의 운영 모습");
            SetOrbit(new Vector3(-.66f, .06f, 1.98f), 2.15f, 58f, 90f, 0f);
            Voice(p1, "guide_follow"); Voice(p2, "serve_start"); Voice(p3, "return_done");
            var guideRun = StartCoroutine(Go(p1, true, .08f, "B3", "B2"));
            StartCoroutine(Walk(walker, new[] { P(-.438f, 1.85f) }, .075f));
            var serveRun = StartCoroutine(Go(p2, false, .16f, "D1_OUT", "A1", "A2"));
            var collectRun = StartCoroutine(MissionThree(p3));
            yield return Wait(5f);
            SetOrbit(new Vector3(-.66f, .08f, 2.1f), 1.7f, 46f, 140f, 0f);
            yield return guideRun;
            yield return serveRun;
            yield return collectRun;
            yield return Wait(1f);
        }

        IEnumerator MissionThree(Pinky p)
        {
            yield return Go(p, true, .12f, "A5");
            yield return Go(p, false, .14f, "A4");
        }

        IEnumerator Leave(Pinky p)
        {
            Caption("회수 끝 · 충전대로 복귀", "FryBot Mobile이 충전대로 돌아가요", "복귀 주행  ·  2배속");
            SetOrbit(new Vector3(-.60f, .08f, 1.75f), 2.1f, 52f, 118f, 0f);
            pinkySpeed *= 2f;
            yield return PickupToHome(p);
        }

        IEnumerator EatChicken(float sec)
        {
            var size = bird.localScale;
            for (float a = 0; a < 1; a += Time.deltaTime / sec)
            {
                bird.localScale = size * (1 - a);
                yield return null;
            }
            bird.gameObject.SetActive(false);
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

            // 대기 후 녹화값만 시간에 따라 보간한다. 배치 보정은 AlignKitchen에서 한 번만 한다.
            yield return Wait(1.5f);
            float dur = MiniJson.F(m["duration"]);
            float t = 0;
            while (t <= dur)
            {
                foreach (var kv in tracks) kv.Key.Set(Sample(kv.Value, t));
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

        void SpinWheels(Pinky p, float dist, float turn = 0)
        {
            if (p.m.joints.TryGetValue("l_wheel_joint", out var l)) l.Set(l.angle + (dist - turn) / p.wheelR);
            if (p.m.joints.TryGetValue("r_wheel_joint", out var r)) r.Set(r.angle + (dist + turn) / p.wheelR);
        }

        // ── 카메라 ──
        void SetOrbit(Vector3 c, float dist, float pitch, float yaw0, float degPerSec)
        {
            camCut = true;
            topView = false;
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
            topView = false;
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
            camCut = true;
            topView = false;
            camShot = () =>
            {
                var c = target() + Vector3.up * 0.05f;
                float y = yaw * Mathf.Deg2Rad, pr = pitch * Mathf.Deg2Rad;
                return (c + new Vector3(Mathf.Sin(y) * Mathf.Cos(pr), Mathf.Sin(pr), Mathf.Cos(y) * Mathf.Cos(pr)) * dist, c);
            };
        }

        void LateUpdate()
        {
            props?.LevelHeld();
            LevelCarried();
            UpdateLeds();
            if (camShot == null) return;
            ApplySubOverride();
            var (pos, look) = (camOverride ?? camShot)();
            float k = 1f - Mathf.Exp(-Time.deltaTime * 2.2f);     // 부드럽게 따라감 (컷 대신 이동)
            if (camPos == Vector3.zero || camCut) { camPos = pos; camLook = look; camCut = false; }
            camPos = Vector3.Lerp(camPos, pos, k);
            camLook = Vector3.Lerp(camLook, look, k);
            cam.transform.position = camPos;
            camUp = camOverride != null ? Vector3.up
                : basketReturnViewActive ? BasketViewUp
                : topView ? Vector3.right : Vector3.up;
            cam.transform.rotation = Quaternion.LookRotation(camLook - camPos, camUp);
            PlaceTags();
            RenderCookingSplit();
            FryBotWristCam.HideEnclosing(cam);
            if (checkStep > 0)
            {
                if (frame % checkStep == 0) FryBotCheck.Run(frame, title.text);
                if (frame % 900 == 0) Debug.Log($"CHECK frame {frame}");
                if (done || frame + 1 >= recordUntil) FryBotCheck.Report();
                if (rt == null)         // 녹화 없이 검사만
                {
                    frame++;
                    if (done || frame >= recordUntil) Application.Quit();
                    return;
                }
            }
            // 창 없는 실행(-batchmode)은 WaitForEndOfFrame 이 오지 않으므로 여기서 바로 찍는다.
            if (rt != null && Application.isBatchMode) { Canvas.ForceUpdateCanvases(); CaptureNow(); }
            else if (rt != null) StartCoroutine(Capture());
#if UNITY_EDITOR
            else if (done) UnityEditor.EditorApplication.isPlaying = false;
#endif
        }

        IEnumerator Capture()
        {
            yield return new WaitForEndOfFrame();
            CaptureNow();
        }

        void CaptureNow()
        {
            if (frame < recordFrom && !done) { ++frame; return; }
            if (stills != null && !stills.Contains(frame)) { frame++; if (done || frame >= recordUntil) Application.Quit(); return; }
            CaptureCookingPanels();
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
