// 그리퍼로 물체 집고 놓기 + 볶음밥 옮기기
// 동작 파일의 그리퍼 기록(0 = 닫힘, 100 = 열림)에 맞춰
//   닫힘 → 그리퍼 끝 근처(9cm 안)의 물체를 그리퍼에 붙임
//   열림 → 떼어서 아래 받침면에 내려놓음 (뒤집개는 거치대로 돌아감)
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    public class FryBotProps
    {
        // 그리퍼 메시 기준 손가락 끝 가운데 (gripper_closed.stl 단면으로 잼)
        static readonly Vector3 FingerTip = new Vector3(-0.008f, 0.09f, 0f);
        const float GrabRange = 0.09f;
        const float RegripGap = 1.6f;      // 열었다가 이 시간 안에 다시 닫으면 고쳐 잡기로 봄 (놓지 않음)

        class Prop
        {
            public string name;
            public Transform t;
            public Vector3 homePos;
            public Quaternion homeRot;
            public bool returnHome;        // 놓으면 원래 자리로 (뒤집개 → 거치대)
            public string releasedBy;
            public float releasedAt = -99f;
            public Vector3 gripPos, anchor;   // 집은 직후의 그리퍼 기준 자세 (수평 유지 계산용)
            public Quaternion gripRot;
            public float level;
        }

        // 각 로봇 전용 메시에서 손끝은 평행 이동하고 연결부만 점진적으로 벌린다.
        class Jaws
        {
            readonly Mesh mesh;
            readonly Vector3[] rest, vertices;
            readonly float[] travel;
            float gap = 0.015f;
            public float Gap => gap;
            public Jaws(Transform grip)
            {
                mesh = grip.GetComponentInChildren<MeshFilter>().mesh;
                rest = mesh.vertices;
                vertices = new Vector3[rest.Length];
                travel = new float[rest.Length];
                for (int i = 0; i < rest.Length; i++)
                    travel[i] = Mathf.Sign(rest[i].z) * Mathf.SmoothStep(0, 0.5f, (rest[i].y - 0.048f) / 0.026f);
            }

            public IEnumerator SetGap(float goal)
            {
                float start = gap;
                for (float a = 0; a < 1; a += Time.deltaTime / 0.22f)
                {
                    Apply(Mathf.SmoothStep(start, goal, a));
                    yield return null;
                }
                Apply(goal);
            }

            void Apply(float value)
            {
                gap = value;
                for (int i = 0; i < rest.Length; i++)
                    vertices[i] = rest[i] + Vector3.forward * ((gap - 0.015f) * travel[i]);
                mesh.vertices = vertices;
                mesh.RecalculateBounds();
            }
        }

        readonly Dictionary<string, Jaws> jaws = new Dictionary<string, Jaws>();
        const float OpenGap = 0.051f;
        const float PlateWidth = 0.0352f;
        readonly FryBotWorld world;
        readonly MonoBehaviour host;
        readonly List<Prop> props = new List<Prop>();
        readonly Dictionary<string, Prop> held = new Dictionary<string, Prop>();
        public Transform lastPlate;        // aa85가 마지막으로 놓은 접시 (배달에 씀)
        Transform rice, singleHolder;
        public Vector3 SingleHolderCenter => singleHolder.TransformPoint(Vector3.up * .016f);
        Transform tray;
        public bool AtSlideEnd { get; private set; }
        public bool OnPinky { get; private set; }
        bool returning;                     // 회수한 그릇을 트레이에서 내리는 중
        public bool Unloaded { get; private set; }
        Pose slideEnd;
        public Transform Node(string name) => world.kitchen.nodes[name];
        public Pose HolderSeat => new Pose(SingleHolderCenter, singleHolder.rotation);
        public Pose TraySeat => new Pose(tray.position, tray.rotation);
        public Pose SlideEndSeat => slideEnd;
        // 원본 동작이 접시를 놓는 곳을 미끄럼틀 입구 가운데로 맞춘 자리
        public Pose SlideEntrySeat(Vector3 recordedPad)
        {
            var slide = world.kitchen.nodes["slide1"];
            var local = slide.InverseTransformPoint(recordedPad);
            return new Pose(slide.TransformPoint(new Vector3(0, 0.0952f, local.z)), slide.rotation);
        }
        public void BeginReturn()
        {
            returning = true;
            foreach (var p in props) if (p.t == lastPlate) p.releasedAt = -99f;
        }
        bool waitingPush, gripperClosedAgain;
        float maxTilt;

        // 접시는 그리퍼가 기울어도 수평을 유지한다. 손끝의 접시 중심 위치는 그대로 둔다.
        public void LevelHeld()
        {
            foreach (var kv in held)
            {
                var p = kv.Value;
                if (p.returnHome || p.level <= 0f) continue;
                var t = p.t;
                if (p.level >= 1f) t.SetLocalPositionAndRotation(p.gripPos, p.gripRot);
                var pin = t.TransformPoint(p.anchor);
                float tilt = Vector3.Angle(t.up, Vector3.up);
                if (tilt > maxTilt + 1f) { maxTilt = tilt; Debug.Log($"Plate level: {kv.Key} removed tilt {tilt:F1} deg"); }
                var level = Quaternion.FromToRotation(t.up, Vector3.up) * t.rotation;
                t.rotation = Quaternion.Slerp(t.rotation, level, p.level);
                t.position += pin - t.TransformPoint(p.anchor);
            }
        }


        public FryBotProps(FryBotWorld world, MonoBehaviour host)
        {
            this.world = world;
            this.host = host;
            var k = world.kitchen.nodes;

            AlignKitchen(k);
            foreach (string id in new[] { "robot1", "robot3" })
            {
                var grip = k[id + "_gripper"];
                var body = k[id + "_joint6"].GetComponentInChildren<MeshRenderer>();
                grip.GetComponentInChildren<MeshRenderer>().sharedMaterial = body.sharedMaterial;
                jaws[id] = new Jaws(grip);
            }
            // 사각 받침은 처음에 비워 둠: 로봇이 받침대에서 접시를 가져와 놓음
            if (k.TryGetValue("plate", out var padPlate)) padPlate.gameObject.SetActive(false);

            foreach (var n in new[] { "plate_slot1", "plate_slot2", "plate_slot3", "plate_slot4", "spatula" })
                if (k.TryGetValue(n, out var t))
                    props.Add(new Prop { name = n, t = t, homePos = t.position, homeRot = t.rotation, returnHome = n == "spatula" });

            // 놓을 때 아래 면을 찾으려고 주방 고정물에 충돌체를 붙임 (로봇·집는 물체 제외)
            foreach (var kv in k)
            {
                if (kv.Key.StartsWith("robot") || kv.Key == "spatula" || kv.Key.StartsWith("plate_slot") || kv.Key == "plate") continue;
                foreach (Transform c in kv.Value)
                {
                    var mf = c.GetComponent<MeshFilter>();
                    if (mf != null && c.GetComponent<Collider>() == null) c.gameObject.AddComponent<MeshCollider>().sharedMesh = mf.sharedMesh;
                }
            }

        }

        // 손가락이 접시 테두리를 확실히 감싸도록 테두리만 6 mm 높임(가로·세로·색·바닥 유지).
        const float RimRaise = .006f;
        static void RaiseRims(Dictionary<string, Transform> nodes)
        {
            var done = new Dictionary<Mesh, Mesh>();
            for (int i = 1; i <= 4; ++i)
                foreach (var mf in nodes["plate_slot" + i].GetComponentsInChildren<MeshFilter>(true))
                {
                    var src = mf.sharedMesh;
                    if (!done.TryGetValue(src, out var high))
                    {
                        high = Object.Instantiate(src);
                        high.name = src.name + "_rim";
                        var v = high.vertices;
                        for (int k = 0; k < v.Length; ++k)
                            if (v[k].y > .012f) v[k].y += RimRaise;
                        high.vertices = v;
                        high.RecalculateBounds();
                        done[src] = high;
                        done[high] = high;
                    }
                    mf.sharedMesh = high;
                }
        }

        // 볶음밥22 동작의 손끝 위치에 맞춘 시연용 배치. 좌표 단위는 m.
        void AlignKitchen(Dictionary<string, Transform> nodes)
        {
            // 시연 준비 때 한 번만 배치한다. 웍은 손잡이 결합점을 축으로 고정한다.
            nodes["robot2_mount"].SetLocalPositionAndRotation(new Vector3(-0.7914f, 0.03f, 0.2014f),
                                                             Quaternion.identity);
            // 고정 본체는 테이블과 평행하게 두고 회전축에서 기존 웍 궤적을 유지한다.
            var first = world.arms["robot2"].joints[0];
            first.rest = Quaternion.Euler(0, -15f, 0) * first.rest;
            first.Set(first.angle);
            var wok = nodes["wok"];
            wok.RotateAround(wok.TransformPoint(Vector3.forward * 0.082f), wok.up, -40f);
            nodes["burner"].localPosition = new Vector3(-0.6653f, 0, 0.2781f);

            // aa1f의 6.5초 손끝을 사각 홈에 두고 17초 위치에 핑키 왼쪽 자리를 맞춘다.
            Vector3 shift = new Vector3(0.0682f, -0.050f, -0.1465f);
            nodes["robot3_mount"].localPosition += shift;
            nodes["robot3_mount"].localRotation = Quaternion.Euler(0, 90f, 0);
            nodes["raised_arm_carton"].localPosition += shift;
            nodes["raised_arm_riser"].localPosition += new Vector3(shift.x, 0, shift.z);
            // aa1f의 제어 상자를 받침 왼쪽에 놓고 하단을 실제 상판 높이에 맞춘다.
            var controller = nodes["controller_raised"];
            controller.localPosition += shift;
            controller.position += Vector3.up * (Bounds(nodes["raised_arm_carton"]).max.y - Bounds(controller).min.y);

            // 접시 전달 위치와 매장 원점 간 차이로 상판을 이동한다.
            // 주방 작업대 아래에 앞다리가 겹치지 않도록 앞쪽 지지는 제자리에 둔다.
            var deck = nodes["enclosure_deck"];
            float offset = world.navNodes["H1"].z - 2.918f;
            foreach (Transform part in deck)
            {
                var bounds = part.GetComponent<Renderer>().bounds;
                if (bounds.min.y > 0.043f || bounds.min.z > 2f)
                    part.position += Vector3.forward * offset;
                else if (bounds.size.z > 1f)
                {
                    float scale = 1f + offset / bounds.size.z;
                    float edge = bounds.min.z;
                    part.localScale = new Vector3(1f, 1f, scale);
                    part.position += Vector3.forward * (edge - part.GetComponent<Renderer>().bounds.min.z);
                }
            }

            // 4구 받침의 홈 중심은 앞에서부터 로컬 z = 81, 27, -27, -81 mm.
            // 기존 6초 손끝 위치에 첫 홈을 맞춘다. 관절과 그리퍼 기록은 그대로 둔다.
            var stand = nodes["plate_stand"];
            var second = nodes["plate_slot2"];
            var pick = second.position + new Vector3(-0.0232f, 0.057f, 0.0447f);
            var firstSeat = new Vector3(0f, 0.008f, 0.081f);
            RaiseFixture(stand, pick - stand.TransformPoint(firstSeat));
            for (int i = 0; i < 4; ++i)
            {
                string key = "plate_slot" + (i + 1);
                if (!nodes.TryGetValue(key, out var dish))
                {
                    dish = Object.Instantiate(second, second.parent);
                    dish.name = key;
                    nodes.Add(key, dish);
                }
                dish.SetPositionAndRotation(stand.TransformPoint(firstSeat - Vector3.forward * (0.054f * i)), stand.rotation);
            }
            RaiseRims(nodes);

            // 27초 손끝에 손잡이 중심을 맞춘다. 뒤집개는 거치대의 자식이다.
            var holder = nodes["spatula_holder"];
            RaiseFixture(holder, new Vector3(0.038f, 0.0325f, 0.02043f));

            // 출력 경로에서 복원한 1구 받침. 사각 홈 바닥은 바닥판에서 16 mm 위.
            nodes["square_pad"].gameObject.SetActive(false);
            var seat = singleHolder = new GameObject("single_holder").transform;
            seat.SetParent(world.kitchen.root, false);
            seat.localPosition = new Vector3(-0.56716f, 0, 0.32997f);
            var mesh = world.LoadMesh("fixtures/single_holder.bin");
            seat.gameObject.AddComponent<MeshFilter>().sharedMesh = mesh;
            seat.gameObject.AddComponent<MeshRenderer>().sharedMaterial = world.Mat(new Color(0, 0.68f, 0.26f), 0, 0.3f);
            seat.gameObject.AddComponent<MeshCollider>().sharedMesh = mesh;
            RaiseFixture(seat, Vector3.up * 0.028f);

            // 87.5초의 접시 밑면 바로 아래에 미끄럼틀 입구를 둔다.
            Vector3 ramp = new Vector3(0.03416f, 0.0186f, -0.03647f);
            nodes["slide1"].localPosition += ramp;
            nodes["slide2"].localPosition += ramp;
            RaiseFixture(nodes["ramp_carton"], ramp);
        }

        void RaiseFixture(Transform fixture, Vector3 delta)
        {
            fixture.localPosition += delta;
            // 높이 차이는 받침 아래에만 채워 상판과 소품의 치수를 유지한다.
            var b = Bounds(fixture);
            var baseBlock = GameObject.CreatePrimitive(PrimitiveType.Cube);
            baseBlock.name = fixture.name + "_base";
            baseBlock.transform.position = new Vector3(b.center.x, b.min.y - delta.y / 2, b.center.z);
            baseBlock.transform.localScale = new Vector3(b.size.x * 0.86f, delta.y, b.size.z * 0.86f);
            baseBlock.GetComponent<Renderer>().sharedMaterial = world.Mat(new Color(0.36f, 0.37f, 0.39f), 0f, 0.25f);
            baseBlock.transform.SetParent(fixture, true);
        }

        // ── 그리퍼 이벤트 ──
        public void Grip(string rid, bool close, float t, float nextCloseIn)
        {
            if (!world.kitchen.nodes.TryGetValue(rid + "_gripper", out var grip)) return;
            if (!jaws.TryGetValue(rid, out var fingers)) return;
            if (close && rid == "robot1" && waitingPush)
            {
                // 놓은 뒤 다시 닫은 손(밀기 동작)은 접시를 집지 않는다.
                gripperClosedAgain = true;
                host.StartCoroutine(fingers.SetGap(0.015f));
                return;
            }
            if (close)
            {
                if (held.TryGetValue(rid, out var current))
                {
                    host.StartCoroutine(fingers.SetGap(current.returnHome ? 0.0445f : PlateWidth));
                    return;
                }
                Vector3 tip = grip.TransformPoint(FingerTip);
                Prop best = null; float bd = GrabRange;
                foreach (var p in props)
                {
                    if (held.ContainsValue(p)) continue;
                    if (rid == "robot3" && (!(AtSlideEnd || returning) || p.t != lastPlate)) continue;
                    if (rid == "robot1" && AtSlideEnd) continue;
                    if (p.releasedBy == rid && t - p.releasedAt < 3f) continue;   // 방금 놓은 것을 다시 집지 않음
                    var b = Bounds(p.t);
                    var c = b.ClosestPoint(tip);
                    float d = Vector3.Distance(c, tip);
                    if (d < bd) { bd = d; best = p; }
                }
                if (best == null)
                {
                    host.StartCoroutine(fingers.SetGap(0.015f));
                    return;
                }
                host.StartCoroutine(fingers.SetGap(best.returnHome ? 0.0445f : PlateWidth));
                if (rid == "robot3") AtSlideEnd = false;
                held[rid] = best;
                Debug.Log($"Grip {rid} {best.name} {t}");
                host.StartCoroutine(Attach(best, grip));
            }
            else
            {
                if (!held.TryGetValue(rid, out var p))
                {
                    host.StartCoroutine(fingers.SetGap(OpenGap));
                    return;
                }
                host.StartCoroutine(fingers.SetGap(OpenGap));
                if (nextCloseIn < RegripGap) return; // 고쳐 잡을 때도 기록대로 손가락을 연다.
                held.Remove(rid);
                p.releasedBy = rid; p.releasedAt = t;
                p.t.SetParent(world.kitchen.root, true);
                if (p.returnHome) host.StartCoroutine(MoveTo(p.t, p.homePos, p.homeRot, 0.5f));
                else if (rid == "robot1" && pouring && lastPlate == p.t)
                {
                    waitingPush = true; gripperClosedAgain = false;
                    host.StartCoroutine(Slide(p.t));
                }
                else if (rid == "robot3" && returning)
                    host.StartCoroutine(Unload(p.t));
                else if (rid == "robot3")
                    host.StartCoroutine(LoadTray(p.t));
                else
                {
                    host.StartCoroutine(Drop(p));
                    if (rid == "robot1") lastPlate = p.t;
                }
            }
        }

        FryBotRice friedRice;
        bool pouring;
        public float JawGap(string robot) => jaws[robot].Gap;

        public void Pour() { pouring = true; }
        public void TossRice(float u) { friedRice?.Toss(u); }
        public bool RiceServed => friedRice != null && friedRice.Served;
        // 식사 장면: 그릇의 음식이 줄어들어 사라진다.
        public IEnumerator EatRice(float sec)
        {
            if (!rice) yield break;
            for (float a = 0; a < 1; a += Time.deltaTime / sec)
            {
                rice.localScale = new Vector3(1 - .55f * a, 1 - a, 1 - .55f * a);
                yield return null;
            }
            rice.gameObject.SetActive(false);
        }

        public void FillPlate(float t)
        {
            if (friedRice == null) friedRice = new FryBotRice(world);
            if (t < 32f) return;
            friedRice.Update(t, pouring ? lastPlate : null);
            if (friedRice.Served) rice = friedRice.Root;
        }

        // 메시 로컬 좌표(m). 접시 윗벽은 반경 15.6~17.6 mm, 높이 9.6~14.4 mm.
        static void GripPose(Prop p, Transform grip, out Vector3 anchor, out Quaternion rotation)
        {
            var obj = p.t;
            Vector3 tip = obj.InverseTransformPoint(grip.TransformPoint(FingerTip));
            Vector3 closing = obj.InverseTransformDirection(grip.forward);
            if (p.name == "spatula")
            {
                // 손잡이 상단의 중심선을 잡고 좁은 면을 손가락 사이에 맞춘다.
                anchor = Vector3.up * Mathf.Clamp(tip.y, 0.106f, 0.112f);
                // 거치대에서 꺼낼 때도 뒤집개 날의 원래 방향을 유지한다.
                rotation = Quaternion.Inverse(grip.rotation) * obj.rotation;
                return;
            }

            // 접시 중심을 기준으로 두 외벽이 손가락 안쪽과 평행해지게 한다.
            Vector3 wall = Mathf.Abs(closing.x) > Mathf.Abs(closing.z) ? Vector3.right : Vector3.forward;
            if (Vector3.Dot(wall, closing) < 0) wall = -wall;
            anchor = Vector3.up * 0.012f;
            rotation = Quaternion.LookRotation(Vector3.forward, Vector3.down)
                     * Quaternion.Inverse(Quaternion.LookRotation(wall, Vector3.up));
        }

        IEnumerator Attach(Prop p, Transform grip)
        {
            Transform obj = p.t;
            GripPose(p, grip, out var anchor, out var target);
            obj.SetParent(grip, true);
            if (p.name != "spatula")
            {
                p.anchor = anchor; p.gripPos = obj.localPosition; p.gripRot = obj.localRotation; p.level = 1f;
                var off = grip.TransformPoint(new Vector3(-0.008f, 0.098f, 0f)) - obj.TransformPoint(anchor);
                float yaw = Vector3.SignedAngle(Flat(grip.forward), Flat(obj.forward), Vector3.up);
                Debug.Log($"Grab check {grip.name} {p.name}: center offset mm {off.magnitude * 1000f:F2}, wall yaw {yaw - 90f * Mathf.Round(yaw / 90f):F2}, gripper tilt {Vector3.Angle(grip.up, Vector3.down):F2}, bowl tilt {Vector3.Angle(obj.up, Vector3.up):F2}");
                yield break;
            }
            var start = obj.localRotation;

            var offset = Vector3.Scale(anchor, obj.localScale);
            p.anchor = anchor; p.level = 0f;
            var from = obj.localPosition + start * offset;
            // 손끝 패드가 접시의 양쪽 윗벽을 감싼다.
            var to = p.name == "spatula" ? FingerTip : new Vector3(-0.008f, 0.098f, 0f);
            for (float a = 0; a < 1f; a += Time.deltaTime / 0.3f)
            {
                if (obj.parent != grip) yield break;
                float s = Mathf.SmoothStep(0, 1, a);
                var rot = Quaternion.Slerp(start, target, s);
                obj.SetLocalPositionAndRotation(Vector3.Lerp(from, to, s) - rot * offset, rot);
                p.level = p.name == "spatula" ? 0f : Mathf.Min(s, .999f);
                yield return null;
            }
            if (obj.parent == grip)
            {
                p.gripPos = to - target * offset; p.gripRot = target; p.level = 1f;
                obj.SetLocalPositionAndRotation(p.gripPos, p.gripRot);
            }
        }

        // slide1과 slide2는 같은 로컬 원점을 쓴다. 중앙 주행면의 단면을 따라간다.
        // 홈 바닥 z=365.4~383.4 mm, 깊이 2 mm.
        const float SeatZ = 0.3744f;
        static Pose SlidePose(Transform slide, float z)
        {
            float y = Mathf.Clamp(0.1065f - 0.325f * z, 0.005f, 0.0947f);
            float slope = Mathf.SmoothStep(0, 18f, (z - 0.025f) / 0.025f)
                        - Mathf.SmoothStep(0, 18f, (z - 0.293f) / 0.029f);
            return new Pose(slide.TransformPoint(new Vector3(0, y + 0.0005f, z)),
                            slide.rotation * Quaternion.Euler(slope, 0, 0));
        }

        IEnumerator Slide(Transform plate)
        {
            var slide = world.kitchen.nodes["slide1"];
            // 손을 여는 동안 밑면을 수평으로 안착시킨다. 수평 위치는 바꾸지 않는다.
            Vector3 entry = slide.InverseTransformPoint(plate.position);
            Debug.Log($"Slide release mm: {entry * 1000f:F2}");
            var initial = plate.rotation;
            var level = Quaternion.LookRotation(Flat(plate.forward), Vector3.up);
            float height = entry.y;
            var turn = Square(Quaternion.identity, Quaternion.Inverse(slide.rotation) * Flat(plate.forward));
            for (float a = 0; a < 1; a += Time.deltaTime / 0.22f)
            {
                entry.y = Mathf.Lerp(height, 0.0947f, a);
                plate.SetPositionAndRotation(slide.TransformPoint(entry), Quaternion.Slerp(initial, level, a));
                yield return null;
            }
            entry.y = 0.0947f;
            plate.SetPositionAndRotation(slide.TransformPoint(entry), level);
            // 로봇이 밀 때까지 입구에서 기다린다. 그리퍼 기록: 87.5 열기 → 91 닫기 → 앞으로 밀기.
            var grip = world.kitchen.nodes["robot1_gripper"];
            float TipZ() => slide.InverseTransformPoint(grip.TransformPoint(FingerTip)).z;
            const float Reach = 0.019f;     // 손끝 중심 → 접시 중심 (접시 반폭 + 손가락 두께)
            const float Lip = 0.050f;       // 여기부터 경사면
            while (!gripperClosedAgain || TipZ() > entry.z - Reach - .012f) yield return null;
            while (TipZ() + Reach < entry.z) yield return null;
            Debug.Log("Plate push contact");
            float z = entry.z, previous = z, speed = 0f;
            while (z < Lip)
            {
                previous = z;
                z = Mathf.Max(z, Mathf.Min(TipZ() + Reach, Lip));
                if (Time.deltaTime > 0 && z > previous) speed = (z - previous) / Time.deltaTime;
                Pose pose = SlidePose(slide, z);
                plate.SetPositionAndRotation(pose.position, Quaternion.Slerp(level, pose.rotation * turn, Mathf.InverseLerp(entry.z, Lip, z)));
                yield return null;
            }
            waitingPush = false;
            Debug.Log("Plate pushed over the lip");
            // 경사면에서는 밀린 속도에서 점점 빨라져 내려간 뒤 홈 앞에서 멈춘다.
            float slideTime = 1.3f;
            float m0 = Mathf.Min(speed * slideTime / (SeatZ - z), 1f), start = z;
            for (float a = 0; a < 1; a += Time.deltaTime / slideTime)
            {
                float s = a * a * (3 - 2 * a) + m0 * a * (1 - a) * (1 - a);
                Pose pose = SlidePose(slide, Mathf.Lerp(start, SeatZ, s));
                plate.SetPositionAndRotation(pose.position, pose.rotation * turn);
                yield return null;
            }
            Pose end = SlidePose(slide, SeatZ);
            plate.SetPositionAndRotation(end.position, end.rotation * turn);
            yield return MoveTo(plate, slide.TransformPoint(new Vector3(0, 0.003f, SeatZ)),
                                slide.rotation * turn, 0.14f);
            slideEnd = new Pose(plate.position, plate.rotation);
            AtSlideEnd = true;
            Debug.Log("Plate at slide end");
        }

        public void SetJaws(string rid, float gap) => host.StartCoroutine(jaws[rid].SetGap(gap));
        public void StartSlide(Transform plate)
        {
            lastPlate = plate; AtSlideEnd = false;
            waitingPush = true; gripperClosedAgain = false;
            host.StartCoroutine(Slide(plate));
        }
        public void PushClose() { gripperClosedAgain = true; host.StartCoroutine(jaws["robot1"].SetGap(0.015f)); }

        public void SetupTray(Transform server)
        {
            // v19 J형. 후면 기둥 중심은 x ±36 mm, z -70.5 mm.
            // 클립의 걸림 돌기는 트레이의 x ±33 mm, 깊이 12 mm 홈에 맞춰 조립했다.
            var cargo = new GameObject("PinkyCargo_v19").transform;
            cargo.SetParent(server, false);
            cargo.localPosition = new Vector3(0, 0.07665f, -0.073f);
            foreach (string part in new[] { "tray_J_square", "clip_R", "clip_L" })
            {
                var piece = new GameObject(part);
                piece.transform.SetParent(cargo, false);
                piece.AddComponent<MeshFilter>().sharedMesh = world.LoadMesh("cargo_v19/" + part + ".bin");
                var color = part == "tray_J_square" ? new Color(0.39f, 0.48f, 0.56f) : new Color(0.19f, 0.23f, 0.27f);
                piece.AddComponent<MeshRenderer>().sharedMaterial = world.Mat(color, 0f, 0.25f);
            }
            if (tray != null) return;      // 그릇 자리는 첫 번째(서빙) 핑키 기준
            tray = new GameObject("PlateSeat").transform;
            tray.SetParent(cargo, false);
            tray.localPosition = new Vector3(-0.0265f, 0.004f, -0.036f);
        }

        IEnumerator LoadTray(Transform plate)
        {
            yield return MoveTo(plate, tray.position, Square(tray.rotation, plate.forward), 0.3f);
            plate.SetParent(tray, true);
            OnPinky = true;
            Debug.Log("Plate on Pinky " + plate.name);
        }

        // 접시는 정사각형이라 지금 방향에서 가장 가까운 90° 방향으로 맞춘다 (놓을 때 헛돌지 않게).
        public static Quaternion Square(Quaternion seat, Vector3 forward)
        {
            var local = Quaternion.Inverse(seat) * forward;
            float yaw = Mathf.Atan2(local.x, local.z) * Mathf.Rad2Deg;
            return seat * Quaternion.Euler(0, 90f * Mathf.Round(yaw / 90f), 0);
        }

        IEnumerator Unload(Transform plate)
        {
            yield return MoveTo(plate, slideEnd.position, Square(slideEnd.rotation, plate.forward), 0.3f);
            Unloaded = true;
            Debug.Log("Plate unloaded from Pinky " + plate.name);
        }

        IEnumerator Drop(Prop p)
        {
            // 사각 홈의 중심과 바닥 높이에 맞추고, 손을 놓을 때 가장 가까운 평행 방향으로 정렬한다.
            var local = singleHolder.InverseTransformDirection(p.t.forward);
            float yaw = Mathf.Atan2(local.x, local.z) * Mathf.Rad2Deg;
            var rotation = singleHolder.rotation * Quaternion.Euler(0, 90f * Mathf.Round(yaw / 90f), 0);
            var center = SingleHolderCenter;
            yield return MoveTo(p.t, center, rotation, .35f);
            Debug.Log($"Single holder {p.name} local mm {singleHolder.InverseTransformPoint(p.t.position)*1000f:F3} yaw {p.t.eulerAngles.y:F2}");
        }

        IEnumerator MoveTo(Transform t, Vector3 pos, Quaternion rot, float sec)
        {
            Vector3 p0 = t.position; Quaternion r0 = t.rotation;
            for (float a = 0; a < 1f; a += Time.deltaTime / sec)
            {
                float s = a * a * (3 - 2 * a);
                t.position = Vector3.Lerp(p0, pos, s);
                t.rotation = Quaternion.Slerp(r0, rot, s);
                yield return null;
            }
            t.position = pos; t.rotation = rot;
        }

        static Vector3 Flat(Vector3 v) { v.y = 0; return v.sqrMagnitude < 1e-8f ? Vector3.forward : v.normalized; }

        public static Bounds Bounds(Transform t)
        {
            var rs = t.GetComponentsInChildren<Renderer>();
            if (rs.Length == 0) return new Bounds(t.position, Vector3.zero);
            var b = rs[0].bounds;
            for (int i = 1; i < rs.Length; i++) b.Encapsulate(rs[i].bounds);
            return b;
        }
    }
}
