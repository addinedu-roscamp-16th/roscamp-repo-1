import csv
from collections import Counter,defaultdict
from simulate import root,cases
clips=list(csv.DictReader((root/'clips.csv').open()))
assert len(clips)==480
assert Counter(c['split'] for c in clips)=={'train':288,'val':96,'test':96}
plan={(c['clip'],c['seat']):c for c in clips}
assert len(plan)==480
assert len(set(c['clip'] for c in clips))==30
for seat in set(c['seat'] for c in clips):
    assert Counter(c['case'] for c in clips if c['seat']==seat)==cases
groups=defaultdict(set)
counts=Counter()
seen=Counter()
for r in csv.DictReader((root/'expected.csv').open()):
    key=r['clip'],r['seat']
    p=plan[key]
    groups[r['clip']].add(r['split'])
    i=int(r['frame'])
    assert i==seen[key] and int(r['ms'])==100*i and r['source']=='SIM'
    assert r['split']==p['split'] and r['case']==p['case']
    occ=p['case'] in ('seated','lean')
    if p['case']=='transition':
        occ=i>=int(p['switch_frame']) if p['arrival']=='1' else i<int(p['switch_frame'])
    assert r['expected']==('OCCUPIED' if occ else 'AVAILABLE')
    counts[r['expected']]+=1
    seen[key]+=1
assert len(seen)==480 and set(seen.values())=={200}
assert all(len(x)==1 for x in groups.values())
print('PASS',counts)
