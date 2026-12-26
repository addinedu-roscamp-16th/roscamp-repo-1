using System.Collections.Generic;
using UnityEngine;

namespace FryBot
{
    // 하나의 동적 메시로 밥알을 옮긴다. 길이는 mm, 시간은 녹화 원본의 초 단위다.
    internal sealed class FryBotRice
    {
        struct Kernel
        {
            public Vector3 pan, target, size, axis;
            public Quaternion spin;
            public float start, flight, speed, width, phase;
        }

        readonly Transform wok;
        // 뒤집개로 두 번 쓸어 담는다(cook_v2.json 에서 셋째·넷째 동작을 잘라냄).
        const float FirstTouch = 44.65f;
        const float Travel = .48f;
        static readonly Vector3 PanDirection = new Vector3(-.854f,0,-.520f).normalized;
        readonly Mesh mesh;
        readonly List<Kernel> grains = new List<Kernel>();
        readonly Vector3[] vertices, normals;
        readonly List<Vector3> unit = new List<Vector3>();
        readonly List<int> pattern = new List<int>();
        readonly System.Random rng = new System.Random(280);
        float Random01() => (float)rng.NextDouble();
        public Transform Root { get; }
        public bool Served { get; private set; }

        public FryBotRice(FryBotWorld world)
        {
            wok = world.kitchen.nodes["wok"];
            Root = new GameObject("Fried rice").transform;
            Root.SetParent(wok, false);
            var colors = new[] {
                new Color(.83f,.48f,.15f), new Color(.98f,.74f,.36f),
                new Color(.94f,.61f,.20f), new Color(1f,.85f,.53f),
                new Color(.96f,.34f,.06f), new Color(.23f,.53f,.10f),
                new Color(1f,.82f,.18f)
            };
            var indices = new List<int>[colors.Length];
            var materials = new Material[colors.Length];
            for (int i=0; i<colors.Length; ++i)
            {
                indices[i] = new List<int>();
                materials[i] = world.Mat(colors[i], 0, .18f);
            }
            // 둥근 쌀알의 공통 표면. 밑면에서 위로 네 개의 띠를 만든다.
            const int sides=8;
            for (int row=0; row<=4; row++)
            {
                float a = (row-2)*Mathf.PI/4;
                for (int k=0; k<sides; k++)
                {
                    float q = 2*Mathf.PI*k/sides;
                    unit.Add(new Vector3(Mathf.Cos(a)*Mathf.Cos(q),Mathf.Sin(a),Mathf.Cos(a)*Mathf.Sin(q)));
                    if (row==4) continue;
                    int l=row*sides+k, r=row*sides+(k+1)%sides;
                    if (row>0) pattern.AddRange(new[]{l,l+sides,r});
                    if (row<3) pattern.AddRange(new[]{r,l+sides,r+sides});
                }
            }
            // 아래층부터 채우고 윗부분은 중심이 높게 마무리한다.
            float[] radii = {6.2f,7.7f,9.1f,10.5f,11f,11f,10.9f,10.7f,9.8f,8.2f,6f,3.4f};
            for (int layer=0;layer<radii.Length;layer++)
            {
                float rad=radii[layer], angle=Random01()*6.28f;
                int count=Mathf.RoundToInt(rad*rad*1.06f);
                for (int j=0;j<count;j++)
                {
                    float a = j*2.399963f+angle;
                    float r = rad*Mathf.Sqrt((j+.5f)/count);
                    float y = 2.85f+layer*1.14f+Random01()*.42f;
                    int id=grains.Count;
                    int color = id%11==0 ? 4 : id%9==0 ? 5 : id%13==0 ? 6 : rng.Next(4);
                    var g=new Kernel {
                        target=new Vector3(r*Mathf.Cos(a),y,r*Mathf.Sin(a)),
                        size=color>=4 ? new Vector3(.95f,.77f,.9f) : new Vector3(1.24f+.23f*Random01(),.69f,.82f),
                        spin=Quaternion.Euler(Random01()*23,Random01()*360,Random01()*16),
                        axis=new Vector3(Random01()-.5f,Random01()-.5f,Random01()-.5f).normalized,
                        speed=110+Random01()*360, width=Random01()*2-1, phase=Random01()*6.28f
                    };
                    grains.Add(g);
                    foreach(int ix in pattern) indices[color].Add(id*unit.Count+ix);
                }
            }
            // 볶음밥22의 뒤집개가 웍 아래쪽으로 움직이는 구간. 한 번에 쏟아지지 않게 시차를 준다.
            float[] starts={FirstTouch,49.55f};
            float[] lengths={.70f,.86f};
            for(int i=0;i<grains.Count;i++)
            {
                var g=grains[i];
                float u=(i+.5f)/grains.Count;
                int pass=u<.48f?0:1;
                float lo=pass==0?0:.48f;
                float hi=pass==0?.48f:1;
                float part=Mathf.Clamp01((u-lo)/(hi-lo));
                g.start=starts[pass]+Travel+lengths[pass]*(.5f+Mathf.Asin(2*part-1)/Mathf.PI)+.13f*Random01();
                g.flight=.215f+.10f*Random01();
                float angle=i*2.399963f, radius=Mathf.Sqrt(Random01());
                g.pan=new Vector3(Mathf.Cos(angle)*radius,Random01(),Mathf.Sin(angle)*radius);
                grains[i]=g;
            }
            vertices=new Vector3[grains.Count*unit.Count];
            normals=new Vector3[vertices.Length];
            mesh=new Mesh {name="Fried rice kernels"};
            mesh.MarkDynamic();
            mesh.vertices=vertices;
            mesh.subMeshCount=indices.Length;
            for(int i=0;i<indices.Length;i++) mesh.SetTriangles(indices[i],i,false);
            Root.gameObject.AddComponent<MeshFilter>().sharedMesh=mesh;
            Root.gameObject.AddComponent<MeshRenderer>().sharedMaterials=materials;
            Draw(0,null);
        }

        void Place(int index, Vector3 p, Quaternion rot)
        {
            var size=grains[index].size;
            int start=index*unit.Count;
            for(int j=0;j<unit.Count;j++)
            {
                var v=unit[j];
                vertices[start+j]=(p+rot*Vector3.Scale(size,v))*.001f;
                normals[start+j]=rot*new Vector3(v.x/size.x,v.y/size.y,v.z/size.z).normalized;
            }
        }

        // 웍질: 웍 안의 알갱이를 위로 띄웠다가 제자리에 받는다. u 0~1 비행, 1 이상은 착지.
        float toss = 1f;
        public void Toss(float u)
        {
            if (Served) return;
            toss = u;
            Draw(0, null);
            toss = 1f;
        }

        public void Update(float t, Transform plate)
        {
            // 첫 접촉 전에는 정점을 다시 쓰지 않는다. 웍의 회전과 이동만 상속한다.
            if (Served || !plate || t < FirstTouch) return;
            Draw(t,plate);
        }

        void Draw(float t, Transform plate)
        {
            bool final = plate!=null && t>=51.65f;
            var dir=PanDirection;
            var across=Vector3.Cross(Vector3.up,dir);
            var worldUp=wok.InverseTransformDirection(Vector3.up);
            var plateRotation=plate ? Quaternion.Inverse(wok.rotation)*plate.rotation : Quaternion.identity;
            var plateCenter=plate ? wok.InverseTransformPoint(plate.position)*1000 : Vector3.zero;
            for(int i=0;i<grains.Count;i++)
            {
                Kernel g=grains[i];
                if(final) { Place(i,g.target,g.spin); continue; }
                float dt=plate ? t-g.start : -20;
                var target = plateCenter+plateRotation*g.target;
                var q=plateRotation*g.spin;
                var lipDir=(dir+across*(.078f*g.width)).normalized;
                var lip=lipDir*73.4f+Vector3.up*(33.4f+.6f*Mathf.Sin(g.phase));
                Vector3 p;
                if(dt<0)
                {
                    float progress=Mathf.Clamp01(1+dt/Travel);
                    float move=progress*progress*(2-progress);
                    // 웍의 실제 내벽 단면을 따라 기울기와 뒤집개에 의해 가장자리까지 밀린다.
                    float side=g.pan.x*16;
                    float along=g.pan.z*12+38;
                    var flat=Vector3.Lerp(dir*along+across*side,lipDir*73.4f,move);
                    float radius=flat.magnitude;
                    float pile=(1-move)*g.pan.y*(1-.6f*g.pan.sqrMagnitude)*10f;
                    float y=3.35f+radius*radius*.00635f+pile;
                    y=Mathf.Lerp(y,lip.y,Mathf.SmoothStep(0,1,Mathf.InverseLerp(62,70,radius)));
                    p=flat+Vector3.up*y;
                    q=Quaternion.AngleAxis(progress*g.speed*.35f,g.axis)*g.spin;
                }
                else if(dt<g.flight)
                {
                    // 미니어처 공간에서 짧은 낙하를 읽을 수 있도록 비행 구간만 늘린다.
                    float a=dt/g.flight;
                    float drop=Mathf.Max(0,Vector3.Dot(lip-target,worldUp));
                    p=Vector3.Lerp(lip,target,a)+worldUp*(drop+.7f)*a*(1-a);
                    q=Quaternion.Slerp(Quaternion.AngleAxis(g.speed*.35f,g.axis)*g.spin,q,a)
                        *Quaternion.AngleAxis(360*a,g.axis);
                }
                else
                {
                    float s=Mathf.Clamp01((dt-g.flight)/.16f);
                    p=target+worldUp*(1.2f*Mathf.Sin(s*Mathf.PI)*(1-s));
                    q=q*Quaternion.AngleAxis(Mathf.Sin(s*Mathf.PI)*13,g.axis);
                }
                float u = toss*(1+.3f*((i*0.37f)%1f));
                if(u>0 && u<1 && i%5!=0)
                {
                    float arc=4*u*(1-u);
                    float height=18+34*((i*0.618f)%1f);
                    p+=worldUp*(height*arc)-dir*(9*arc*g.pan.y);
                    q=Quaternion.AngleAxis(360*u,g.axis)*q;
                }
                Place(i,p,q);
            }
            if(final)
            {
                Root.SetParent(plate,false);
                Root.SetLocalPositionAndRotation(Vector3.zero,Quaternion.identity);
                Served=true;
                Debug.Log($"Rice served {grains.Count} kernels on {plate.name}");
            }
            mesh.vertices=vertices;
            mesh.normals=normals;
            mesh.RecalculateBounds();
        }
    }
}
