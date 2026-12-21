"""Validate cooking replay data without starting Unity or ROS."""
from pathlib import Path
import struct
import numpy as np
here=Path(__file__).resolve().parent
parts=[row.split('\t') for row in (here/'parts.tsv').read_text().splitlines()]
poses=np.fromfile(here/'poses.bin','<f4').reshape(-1,len(parts)*7+2)
assert np.isfinite(poses).all()
p=poses[:,:-2].reshape(len(poses),-1,7)
names=[row[0] for row in parts]
assert not any('rice' in n.lower() or 'pinky' in n.lower() for n in names)
assert np.max(abs(np.linalg.norm(p[:,:,3:],axis=2)-1))<1e-4
assert np.allclose(poses[:,-2:].max(axis=0),.051)
assert np.allclose(poses[:,-2:].min(axis=0),.015)
plate=p[:,names.index('plate_slot1'),:3]*1000
def location(t,point):
    loc=plate[min(int(t*30),len(p)-1)]
    assert np.linalg.norm(loc-point)<1,(t,loc)
    print(f'{t:5.1f}s  plate XYZ (mm) {loc.round(1)}')
location(0,[281.7,137.6,65])
location(14,[330,567.2,44])
location(60,[818.9,476.3,100.6])
location(83,[959.9,713.1,150.6])
assert np.max(abs(plate[-15:]-plate[-1]))<.1
for name in ('robot1_gripper','robot2_wok_tool','robot3_gripper','wok','spatula'):
    assert np.max(np.ptp(p[:,names.index(name),:3],axis=0))>.05,name
def count(f):
    with f.open('rb') as s:
        s.seek(80)
        n=struct.unpack('<I',s.read(4))[0]
    assert n>0 and f.stat().st_size==84+50*n
    return n
total=sum(count(f) for f in (here/'static').glob('*.stl'))+sum(count(here/'parts'/row[1]) for row in parts)
print(f'{len(p)} frames, {len(parts)} moving meshes, {total} triangles')
original=here.parent/'Map/meshes'
if original.is_dir():
    # Local vs world-space STL export can reject different near-zero-area faces.
    from collections import defaultdict
    def area(path):
        v=np.fromfile(path,offset=84,dtype='3f,(3,3)f,u2')['f1']
        a,b,c=v.transpose(1,0,2)
        return np.linalg.norm(np.cross(b-a,c-a),axis=1).sum(dtype=float)*.5
    reference={f.stem:area(f) for f in original.glob('*.stl')}
    combined=defaultdict(float,{f.stem:area(f) for f in (here/'static').glob('*.stl')})
    for _,file,color in parts:
        combined[color]+=area(here/'parts'/file)
    assert reference.keys()==combined.keys()
    for key in reference:
        assert np.isclose(combined[key],reference[key],atol=1e-8,rtol=1e-5),key
    print('Surface areas checked for',len(reference),'colors')
