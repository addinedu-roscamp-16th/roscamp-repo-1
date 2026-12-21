using System.IO;
using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    public class FryBotMap : MonoBehaviour
    {
        Vector3 center;
        float yaw, pitch, distance;
        void Start() { ResetView(); }
        void ResetView()
        {
            center = new Vector3(-0.6f,0.09f,1.5f);
            yaw = 30; pitch = 46; distance = 4.15f;
        }
        void LateUpdate()
        {
            if (Input.GetKeyDown(KeyCode.R)) ResetView();
            if (Input.GetKeyDown(KeyCode.Escape)) Application.Quit();
            if (Input.GetMouseButton(0)) {
                yaw += Input.GetAxis("Mouse X")*4;
                pitch = Mathf.Clamp(pitch-Input.GetAxis("Mouse Y")*4, 2, 89);
            }
            if (Input.GetMouseButton(1))
                center -= (transform.right*Input.GetAxis("Mouse X")+transform.up*Input.GetAxis("Mouse Y"))*distance*.024f;
            distance = Mathf.Clamp(distance*Mathf.Pow(.85f,Input.mouseScrollDelta.y),.12f,10);
            transform.rotation = Quaternion.Euler(pitch,yaw,0);
            transform.position = center - transform.forward*distance;
        }
        static void Write(BinaryWriter b, Vector3 v) { b.Write(v.x); b.Write(v.y); b.Write(v.z); }
        static Vector3 Ros(Vector3 p) { return new Vector3(p.z,-p.x,p.y); }
        public static void Export(string dir, HashSet<Transform> exclude = null)
        {
            Directory.CreateDirectory(dir);
            var groups = new Dictionary<string,List<Vector3>>();
            foreach (var mf in Object.FindObjectsByType<MeshFilter>(FindObjectsSortMode.None)) {
                if (exclude != null && exclude.Contains(mf.transform)) continue;
                var mr=mf.GetComponent<MeshRenderer>();
                if (!mr || !mr.enabled || !mf.sharedMesh || mf.name=="Lab Floor") continue;
                var key=ColorUtility.ToHtmlStringRGB(mr.sharedMaterial.color);
                if (!groups.ContainsKey(key)) groups[key]=new List<Vector3>();
                var points=groups[key];
                var v=mf.sharedMesh.vertices;
                var ids=mf.sharedMesh.triangles;
                for(int i=0;i<v.Length;i++) v[i]=Ros(mf.transform.TransformPoint(v[i]));
                for(int i=0;i<ids.Length;i+=3) {
                    var a=v[ids[i]]; var b=v[ids[i+2]]; var c=v[ids[i+1]];
                    if(Vector3.Cross(b-a,c-a).sqrMagnitude<1e-24f) continue;
                    points.Add(a); points.Add(b); points.Add(c);
                }
            }
            foreach(var pair in groups) {
                var p=pair.Value;
                if(p.Count==0) continue;
                using(var f=new BinaryWriter(File.Create(Path.Combine(dir,pair.Key+".stl")))) {
                    f.Write(new byte[80]); f.Write(p.Count/3);
                    for(int i=0;i<p.Count;i+=3) {
                        var n=Vector3.Cross(p[i+1]-p[i],p[i+2]-p[i]);
                        Write(f,n/n.magnitude); Write(f,p[i]); Write(f,p[i+1]); Write(f,p[i+2]); f.Write((ushort)0);
                    }
                }
            }
            Debug.Log("Exported map colors "+groups.Count);
        }
    }
}
