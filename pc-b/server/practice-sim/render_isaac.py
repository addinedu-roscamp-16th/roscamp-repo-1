"""Run with Isaac Sim 5.1 python.sh render_isaac.py scene.usd SIM_001"""
import sys, csv, itertools
from pathlib import Path
scene,clip=sys.argv[1:3]
root=Path(__file__).resolve().parent
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
try:
    import omni.usd
    import omni.replicator.core as rep
    from pxr import UsdGeom
    from PIL import Image
    ctx=omni.usd.get_context()
    if not ctx.open_stage(str(Path(scene).resolve())):raise RuntimeError(scene)
    while ctx.get_stage_loading_status()[2]:app.update()
    stage=ctx.get_stage()
    camera='/World/C920'
    if not stage.GetPrimAtPath(camera).IsA(UsdGeom.Camera):raise ValueError(camera)
    with (root/'expected.csv').open() as f:
        data=[r for r in csv.DictReader(f) if r['clip']==clip]
    if len(data)!=3200:raise ValueError(clip)
    variants={}
    for seat in sorted(set(r['seat'] for r in data)):
        path='/World/Seats/'+seat.replace('-','_')
        prim=stage.GetPrimAtPath(path)
        if not prim:raise ValueError(path)
        v=prim.GetVariantSets().GetVariantSet('pose')
        missing={r['actor'] for r in data if r['seat']==seat}-set(v.GetVariantNames())
        if missing:raise ValueError((path,missing))
        variants[seat]=v
    dest=root/'rendered'/clip
    dest.mkdir(parents=True,exist_ok=False)
    rep.orchestrator.set_capture_on_play(False)
    product=rep.create.render_product(camera,(1920,1080))
    rgb=rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach([product])
    with (dest/'paired.csv').open('x',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=[*data[0],'image'])
        writer.writeheader()
        for frame,rows in itertools.groupby(data,key=lambda r:r['frame']):
            rows=list(rows)
            for row in rows:
                v=variants[row['seat']]
                if v.GetVariantSelection()!=row['actor']:
                    if not v.SetVariantSelection(row['actor']):raise RuntimeError(row)
            rep.orchestrator.step(rt_subframes=4,delta_time=0.0)
            pixels=rgb.get_data()
            if pixels.shape[:2]!=(1080,1920):raise RuntimeError(frame)
            name=f'{int(frame):04}.png'
            Image.fromarray(pixels[:,:,:3]).save(dest/name)
            for row in rows:
                if variants[row['seat']].GetVariantSelection()!=row['actor']:raise RuntimeError(row)
                writer.writerow(dict(row,image=name))
finally:
    app.close()
