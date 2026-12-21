using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace FryBot
{
    public partial class FryBotDirector
    {
        bool exportCooking, sequenceDone;
        IEnumerator CookOnly()
        {
            yield return PlayMotion(Motion("fried_rice"),cookRate);
            if (!props.AtSlideEnd) { Debug.LogError("Missing plate at slide"); Application.Quit(1); yield break; }
            yield return PlayMotion(Motion("plate"),plateRate);
            if (!props.OnPinky) { Debug.LogError("Missing plate on tray"); Application.Quit(1); yield break; }
            sequenceDone = true;
        }

        // Unity local coordinates to ROS. The basis change reverses winding and the rotation axis.
        static Vector3 ToRos(Vector3 p) => new Vector3(p.z,-p.x,p.y);
        static void Put(BinaryWriter w, Vector3 v) {w.Write(v.x);w.Write(v.y);w.Write(v.z);}
        static void WritePart(string path, Mesh mesh)
        {
            var vertices=mesh.vertices;
            var ids=mesh.triangles;
            using (var w=new BinaryWriter(File.Create(path))) {
                w.Write(new byte[80]);
                w.Write(0);
                int count=0;
                for(int i=0;i<ids.Length;i+=3) {
                    Vector3 a=ToRos(vertices[ids[i]]), b=ToRos(vertices[ids[i+2]]), c=ToRos(vertices[ids[i+1]]);
                    var n=Vector3.Cross(b-a,c-a);
                    if(n.sqrMagnitude<1e-24f) continue;
                    Put(w,n/n.magnitude); Put(w,a); Put(w,b); Put(w,c); w.Write((ushort)0);
                    count++;
                }
                w.Seek(80,SeekOrigin.Begin);w.Write(count);
            }
        }

        IEnumerator ExportCooking(string dir)
        {
            Time.captureFramerate=30;
            Application.targetFrameRate=-1;
            QualitySettings.vSyncCount=0;
            capGroup.gameObject.SetActive(false);
            var receiver=pinkies[0].m.root;
            receiver.SetPositionAndRotation(world.navNodes["D1_STOP"], Quaternion.Euler(0,-world.dockYaw["D1_STOP"],0));
            string parts=Path.Combine(dir,"parts");
            Directory.CreateDirectory(parts);
            var moving=new List<Transform>();
            var excluded=new HashSet<Transform>();
            var files=new Dictionary<Mesh,string>();
            using(var spec=new StreamWriter(Path.Combine(dir,"parts.tsv"))) {
                foreach(var entry in world.kitchen.nodes) {
                    var name=entry.Key;
                    if (!(name.StartsWith("robot") || name=="wok" || name=="spatula" || name=="plate_slot1")) continue;
                    if (name.EndsWith("_mount") || name.EndsWith("_g_base") || name.EndsWith("_joint1")) continue;
                    foreach(Transform child in entry.Value) {
                        var mf=child.GetComponent<MeshFilter>();
                        if(!mf || !child.gameObject.activeInHierarchy) continue;
                        var mesh=mf.sharedMesh;
                        if(!files.TryGetValue(mesh,out var fn)) {
                            fn="mesh_"+files.Count+".stl"; files[mesh]=fn;
                            WritePart(Path.Combine(parts,fn),mesh);
                        }
                        var color=ColorUtility.ToHtmlStringRGB(child.GetComponent<MeshRenderer>().sharedMaterial.color);
                        spec.WriteLine(name+"\t"+fn+"\t"+color);
                        moving.Add(child); excluded.Add(child);
                    }
                }
            }
            FryBotMap.Export(Path.Combine(dir,"static"),excluded);
            Debug.Log("RViz moving meshes "+moving.Count);
            StartCoroutine(CookOnly());
            int frames=0;
            using(var w=new BinaryWriter(File.Create(Path.Combine(dir,"poses.bin")))) {
                while(!sequenceDone) {
                    yield return null;
                    foreach(var part in moving) {
                        Put(w,ToRos(part.position));
                        var q=part.rotation;
                        w.Write(-q.z); w.Write(q.x); w.Write(-q.y); w.Write(q.w);
                    }
                    w.Write(props.JawGap("robot1")); w.Write(props.JawGap("robot3"));
                    frames++;
                }
            }
            Debug.Log("RViz cooking frames "+frames);
            Application.Quit();
        }
    }
}
