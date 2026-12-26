// 핑키 주행: 지도 노드에서 멈춤 → 제자리 회전 → 직선 주행 (전진 또는 후진). 곡선 없음.
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    public partial class FryBotDirector
    {
        float headingWorst, turnDrift;

        // 팀 저장소 test_map_v08/roadmap.json 의 노드 (ROS x, y). 이 장면 좌표: X = -y - 0.474, Z = x + 1.122
        void UseMapV08()
        {
            var nodes = new Dictionary<string, Vector2>
            {
                { "A1", new Vector2(.24f, .44f) }, { "B1", new Vector2(.24f, -.036f) }, { "A2", new Vector2(.4615f, .439f) }, { "B2", new Vector2(.4615f, -.036f) },
                { "A3", new Vector2(.799f, .439f) }, { "B3", new Vector2(.799f, -.036f) }, { "A4", new Vector2(1.199f, .439f) }, { "B4", new Vector2(1.199f, -.036f) },
                { "A5", new Vector2(1.474f, .439f) }, { "B5", new Vector2(1.474f, -.036f) }, { "D1_IN", new Vector2(.08f, .22f) }, { "C2", new Vector2(.799f, .2015f) },
                { "C3", new Vector2(1.474f, .2015f) }, { "D1_STOP", new Vector2(-.048f, .243f) }, { "H1", new Vector2(1.722f, -.043f) }, { "H2", new Vector2(1.727f, .187f) },
                { "H3", new Vector2(1.721f, .421f) }, { "N1", new Vector2(-.03f, .52f) }, { "N2", new Vector2(-.03f, -.14f) },
            };
            float y = world.navNodes["H1"].y;
            foreach (var kv in nodes) world.navNodes[kv.Key] = new Vector3(-kv.Value.y - .474f, y, kv.Value.x + 1.122f);
            // 지도 노드가 아닌 장면용 지점: 조리대 대기 정렬(3 cm 앞), 곧장 빠져나오는 지점(D1_IN 높이)
            var stop = world.navNodes["D1_STOP"];
            world.navNodes["D1_WAIT"] = stop + new Vector3(0, 0, .03f);
            world.navNodes["A5_OUT"] = world.navNodes["A5"] + new Vector3(0, 0, -.045f);
            world.navNodes["B5_OUT"] = new Vector3(world.navNodes["H1"].x, y, world.navNodes["A5"].z - .045f);
            world.navNodes["D1_OUT"] = new Vector3(stop.x, y, world.navNodes["D1_IN"].z);
        }

        // 조리대 대기 자세: 벽·축에 곧게, 적재칸이 로봇팔 쪽 (yaw 0)
        float PickYaw => 0f;

        // 통로에서 대각선으로 적재 위치의 연장선(D1_OUT)에 들어온 뒤, 벽을 보고 곧게 끝까지 진입 →
        // 그 자리에서 180도 돌고 정지 (후진 없음). 정지 위치·방향은 D1_STOP, yaw 0 으로 이전과 같다.
        IEnumerator DockPickup(Pinky p)
        {
            yield return Go(p, false, 0, "D1_OUT", "D1_STOP");
            yield return Wait(.65f);
            yield return Turn(p, PickYaw);
            Debug.Log($"Pickup wait yaw {p.m.root.eulerAngles.y:F2} deg at {p.Pos.ToString("F4")}");
        }

        IEnumerator Turn(Pinky p, float yaw)
        {
            float cur = p.m.root.eulerAngles.y;
            float turned = Mathf.Abs(Mathf.DeltaAngle(cur, yaw)), worst = float.MaxValue; string against = "";
            var at = p.Pos;
            while (Mathf.Abs(Mathf.DeltaAngle(cur, yaw)) > .05f)
            {
                float nxt = Mathf.MoveTowardsAngle(cur, yaw, pinkyTurn * Time.deltaTime);
                SpinWheels(p, 0, Mathf.DeltaAngle(cur, nxt) * Mathf.Deg2Rad * .04f);
                cur = nxt;
                p.m.root.rotation = Quaternion.Euler(0, cur, 0);
                turnDrift = Mathf.Max(turnDrift, Vector3.Distance(at, p.Pos));
                float c = Clearance(p, out var what);
                if (c < worst) { worst = c; against = what; }
                yield return null;
            }
            p.m.root.rotation = Quaternion.Euler(0, yaw, 0);
            if (turned > .5f) Debug.Log($"Turn {p.m.root.name} at ({p.Pos.x:F3},{p.Pos.z:F3}) {turned:F1} deg: min clearance {worst * 1000f:F1} mm vs {against}");
        }

        IEnumerator Go(Pinky p, bool reverse, float speed, params string[] nodes)
        {
            foreach (var name in nodes)
            {
                Vector3 a = p.Pos, b = world.navNodes[name];
                var dir = b - a; dir.y = 0;
                float len = dir.magnitude;
                if (len < .002f) continue;
                float yaw = Mathf.Atan2(dir.x, dir.z) * Mathf.Rad2Deg + (reverse ? 180f : 0f);
                if (Mathf.Abs(Mathf.DeltaAngle(p.m.root.eulerAngles.y, yaw)) > .5f)
                {
                    yield return Wait(.15f);
                    yield return Turn(p, yaw);
                    yield return Wait(.1f);
                }
                else p.m.root.rotation = Quaternion.Euler(0, yaw, 0);
                float d = 0, worst = float.MaxValue, err = 0; string against = "";
                while (d < len)
                {
                    float v = (speed > 0 ? speed : pinkySpeed) * Mathf.Clamp01(Mathf.Min(d + .02f, len - d + .02f) / .05f + .2f);
                    float step = Mathf.Min(v * Time.deltaTime, len - d);
                    var before = p.Pos;
                    d += step;
                    p.m.root.position = Vector3.Lerp(a, b, d / len);
                    var move = p.Pos - before;
                    if (move.magnitude > 1e-6f)     // 프레임마다 이동 방향과 몸체 방향이 같은지
                        err = Mathf.Max(err, Vector3.Angle(move, p.m.root.forward * (reverse ? -1f : 1f)));
                    SpinWheels(p, reverse ? -step : step);
                    float c = Clearance(p, out var what);
                    if (c < worst) { worst = c; against = what; }
                    yield return null;
                }
                headingWorst = Mathf.Max(headingWorst, err);
                p.at = name;
                Debug.Log($"Move {p.m.root.name} {(reverse ? "reverse" : "forward")} to {name}: heading error max {err:F2} deg, min clearance {worst * 1000f:F1} mm vs {against}");
            }
        }

        IEnumerator GuideOut(Pinky p) { yield return Go(p, true, .12f, "B5"); yield return Turn(p, 90f); }
        IEnumerator HomeFromTable(Pinky p) { yield return Go(p, false, 0, "A5", "C3", "B5", "H1"); yield return Park(p); }
        IEnumerator Park(Pinky p)
        {
            yield return Turn(p, 0f);
            Voice(p, "go_home"); Debug.Log("Home " + p.at);
        }
        IEnumerator HomeToPickup(Pinky p)
        {
            yield return Go(p, true, .14f, "B5");
            yield return Go(p, false, 0, "B4", "B3", "B2", "B1");
            yield return DockPickup(p);
            Debug.Log("Server docked at pickup");
        }
        IEnumerator PickupToTable(Pinky p) { yield return Go(p, false, 0, "D1_OUT", "A1", "A2", "A3", "A4"); }
        IEnumerator HomeToTable(Pinky p)
        {
            // 안내와 같은 통로·방향. 충전대에서 곧게 후진한 뒤, 통로를 4.5 cm 앞으로 당긴 한 직선으로 감
            // (A5 에서 그대로 돌면 충전 중인 핑키 3과 닿음)
            yield return Go(p, true, .14f, "B5_OUT");
            yield return Go(p, false, 0, "A5_OUT", "A4");
        }
        IEnumerator TableToPickup(Pinky p)
        {
            yield return Go(p, false, 0, "A3", "A2", "A1");
            yield return DockPickup(p);
        }
        IEnumerator PickupToHome(Pinky p)
        {
            yield return Go(p, false, 0, "D1_OUT", "B1", "B2", "B3", "B4", "B5", "H1");
            yield return Park(p);
        }

        // 충전대 벽의 ArUco 마커 (핑키1=10, 2=6, 3=5 · 팀 도킹 코드의 5x5_250)
        void WallMarkers()
        {
            var unlit = Shader.Find("Sprites/Default");
            for (int i = 1; i <= 3; i++)
            {
                var tex = new Texture2D(2, 2, TextureFormat.RGBA32, true) { wrapMode = TextureWrapMode.Clamp, anisoLevel = 8 };
                tex.LoadImage(System.IO.File.ReadAllBytes(System.IO.Path.Combine(Application.streamingAssetsPath, $"FryBot/markers/h{i}.png")));
                var go = new GameObject("marker H" + i);
                go.transform.position = new Vector3(world.navNodes["H" + i].x, world.storeFloorY + .092f, 2.9695f);
                var mesh = new Mesh();
                float h = .030f;
                mesh.vertices = new[] { new Vector3(-h, -h), new Vector3(h, -h), new Vector3(h, h), new Vector3(-h, h) };
                mesh.uv = new[] { new Vector2(0, 0), new Vector2(1, 0), new Vector2(1, 1), new Vector2(0, 1) };
                mesh.colors = new[] { Color.white, Color.white, Color.white, Color.white };
                mesh.triangles = new[] { 0, 2, 1, 0, 3, 2 };
                go.AddComponent<MeshFilter>().sharedMesh = mesh;
                go.AddComponent<MeshRenderer>().sharedMaterial = new Material(unlit) { mainTexture = tex };
            }
        }
    }
}
