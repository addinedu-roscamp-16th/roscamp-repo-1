// -frybotDump <파일>: 배치가 끝난 장면의 변환·메시 이름을 적는다 (동작 생성 도구용)
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using UnityEngine;

namespace FryBot
{
    static class FryBotDump
    {
        static string F(float v) => v.ToString("R", CultureInfo.InvariantCulture);
        static string V(Vector3 v) => $"[{F(v.x)},{F(v.y)},{F(v.z)}]";
        static string Q(Quaternion q) => $"[{F(q.x)},{F(q.y)},{F(q.z)},{F(q.w)}]";

        public static void Write(string path, params Transform[] roots)
        {
            var rows = new List<string>();
            void Walk(Transform t, int parent)
            {
                int id = rows.Count;
                var mf = t.GetComponent<MeshFilter>();
                var sb = new StringBuilder($"{{\"name\":\"{t.name}\",\"parent\":{parent},\"pos\":{V(t.localPosition)},\"rot\":{Q(t.localRotation)},\"scale\":{V(t.localScale)},\"wpos\":{V(t.position)},\"wrot\":{Q(t.rotation)}");
                if (mf != null && mf.sharedMesh != null) sb.Append($",\"mesh\":\"{mf.sharedMesh.name}\"");
                sb.Append("}");
                rows.Add(sb.ToString());
                foreach (Transform c in t) Walk(c, id);
            }
            foreach (var r in roots) Walk(r, -1);
            File.WriteAllText(path, "[\n" + string.Join(",\n", rows) + "\n]\n");
        }
    }
}
