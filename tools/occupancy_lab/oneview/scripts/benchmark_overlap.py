"""Read-only benchmark on paired live previews including local HTTP and decoding."""
import json
from time import perf_counter,sleep
from urllib.request import urlopen
import numpy as np


def run(n=50):
    rows=[]
    for i in range(n+1):
        start=perf_counter()
        with urlopen('http://127.0.0.1:5185/poses',timeout=3) as r:
            item=json.load(r)
        if not item.get('objects') or not all(item['tables']):
            raise RuntimeError('Missing paired observations')
        rows.append(item)
        sleep(max(.22,.3-(perf_counter()-start)))
    assert len({r['ts'] for r in rows})==len(rows)
    print(json.dumps(dict(n=n,initial=rows[0]['pair_ms'],
        pair_ms=dict(zip(['p50','p95','max'],np.percentile([r['pair_ms'] for r in rows[1:]],[50,95,100]))),
        final=rows[-1]),indent=2))


if __name__=='__main__':
    run()
