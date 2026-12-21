import json,urllib.request
with urllib.request.urlopen('http://127.0.0.1:5174/streams',timeout=3) as r:
    d=json.load(r)
    assert set(d)=={'LKZC','C920'} and all(v['live'] for v in d.values()),d
