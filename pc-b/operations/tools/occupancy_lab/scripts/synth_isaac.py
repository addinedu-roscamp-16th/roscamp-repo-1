"""Render only the requested seat layers in an isolated Isaac Sim process."""
from pathlib import Path
import json
import sys


def render(manifest, output):
    import numpy as np
    import omni.usd
    import omni.replicator.core as rep
    from PIL import Image
    from synth_scene import geometry, stage_for_isaac, set_actor

    output.mkdir(parents=True, exist_ok=True)
    scene = output/'seat.usda'
    base = stage_for_isaac(scene)
    base.GetRootLayer().Save()
    del base
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(scene.resolve())):
        raise RuntimeError('OpenUSD stage failed')
    stage = ctx.get_stage()
    product = rep.create.render_product('/World/SeatCamera', (128,128))
    rgb,depth = [rep.AnnotatorRegistry.get_annotator(k) for k in ('rgb','distance_to_camera')]
    for a in (rgb,depth):
        a.attach([product])
    jobs = json.loads(manifest.read_text())
    for i,(name,(actor,seed,phase)) in enumerate(jobs.items()):
        set_actor(stage,geometry(actor,seed,phase))
        rep.orchestrator.step(rt_subframes=8 if not i else 3,delta_time=0.0)
        colors = np.asarray(rgb.get_data()).reshape(128,128,-1)[:,:,:3]
        d = np.asarray(depth.get_data()).reshape(128,128)
        visible = np.isfinite(d) & (d>0) & (d<5)
        if actor!='passer' and (not visible.any() or visible.all() or not colors[visible].any()):
            raise RuntimeError('Invalid RGB or depth mask '+name)
        Image.fromarray(np.dstack([colors,visible.astype(np.uint8)*255])).save(output/name)
        if i%50==0:
            print('RENDER',i+1,len(jobs),flush=True)
    for a in (rgb,depth):
        a.detach([product])
    product.destroy()
    print('RENDER_PASS',len(jobs),flush=True)


if __name__=='__main__':
    manifest, output = map(Path, sys.argv[1:3])
    sys.argv = sys.argv[:1]
    from isaacsim import SimulationApp
    app = SimulationApp({'headless':True,'multi_gpu':False,'width':128,'height':128})
    try:
        render(manifest,output)
    finally:
        app.close()
