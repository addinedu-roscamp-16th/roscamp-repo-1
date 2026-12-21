"""Shared 3D primitives for CPU and OpenUSD / Isaac Sim replay.

Local axes: x right, y up, z towards an orthographic camera. One square
is mapped to a C920 seat crop, not a metric model of the restaurant.
"""
import random


def geometry(actor, seed, phase=0):
    """Return (shape, center, half sizes, sRGB) for a miniature occupant/prop."""
    rng = random.Random(seed)
    shirt = rng.choice([(38,87,148), (184,61,42), (40,125,91),
                        (63,55,66), (212,191,144), (214,219,230)])
    skin = rng.choice([(197,137,94), (228,169,121), (152,100,74)])
    x = rng.uniform(-.12,.12)
    y = rng.uniform(-.06,.06)
    w = rng.uniform(.24,.35)
    out = []
    def add(shape, pos, size, color):
        out.append((shape,pos,size,color))
    if actor in ('seated','lean','passer'):
        lean = rng.choice([-.26,.26]) if actor == 'lean' else 0
        if actor == 'passer':
            x = phase/10 - .95
            y += .13
        for side in (-1,1):
            add('sphere',(x+side*.125,y-.21,.14),(.113,.21,.13),(45,53,75))
            add('sphere',(x+side*w+lean*.55,y,.28),(.086,.19,.105),shirt)
            add('sphere',(x+side*w+lean*.55,y-.15,.34),(.074,.084,.074),skin)
        add('sphere',(x+lean*.5,y,.26),(w,.34,.20),shirt)
        add('sphere',(x+lean,y+.19,.48),(.181,.18,.17),skin)
        add('sphere',(x+lean,y+.254,.54),(.187,.135,.151),(56,40,37))
    elif actor == 'bag':
        size = rng.uniform(.12,.26)
        add('cube',(x,y-.08,.15),(size,size*.82,.14),shirt)
        for i in (-1,1):
            add('cube',(x+i*size*.46,y+size*.75,.18),(.018,.085,.018),(69,53,43))
        add('cube',(x,y+size*.75+.08,.18),(size*.5,.018,.018),(69,53,43))
    elif actor not in ('empty','lighting','shifted'):
        raise ValueError(actor)
    return out


def stage_for_isaac(path):
    from pxr import Usd, UsdGeom, UsdLux, Gf
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    world = UsdGeom.Xform.Define(stage,'/World')
    stage.SetDefaultPrim(world.GetPrim())
    cam = UsdGeom.Camera.Define(stage,'/World/SeatCamera')
    cam.CreateProjectionAttr('orthographic')
    cam.CreateHorizontalApertureAttr(10.)
    cam.CreateVerticalApertureAttr(10.)
    cam.AddTranslateOp().Set(Gf.Vec3d(0,0,3))
    light = UsdLux.DomeLight.Define(stage,'/World/Sky')
    light.CreateIntensityAttr(600.)
    sun = UsdLux.DistantLight.Define(stage,'/World/Sun')
    sun.CreateIntensityAttr(1800.)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-25,-35,0))
    return stage


def set_actor(stage, parts):
    from pxr import UsdGeom, Gf
    path = '/World/Actor'
    if stage.GetPrimAtPath(path):
        stage.RemovePrim(path)
    UsdGeom.Xform.Define(stage,path)
    for j,(kind,center,half,color) in enumerate(parts):
        target = f'{path}/Part_{j}'
        if kind == 'sphere':
            prim = UsdGeom.Sphere.Define(stage,target)
            prim.CreateRadiusAttr(1.)
        else:
            prim = UsdGeom.Cube.Define(stage,target)
            prim.CreateSizeAttr(2.)
        prim.AddTranslateOp().Set(Gf.Vec3d(*center))
        prim.AddScaleOp().Set(Gf.Vec3f(*half))
        prim.CreateDisplayColorAttr([Gf.Vec3f(*[(v/255)**2.2 for v in color])])


if __name__ == '__main__':
    import sys
    from pxr import Usd
    scene = stage_for_isaac(sys.argv[1])
    set_actor(scene,geometry('seated',7400))
    scene.GetRootLayer().Save()
    reopened = Usd.Stage.Open(sys.argv[1])
    assert reopened.GetDefaultPrim() and reopened.GetPrimAtPath("/World/Actor/Part_0")
