"""Score every near observation, separating visual decisions and predictions."""
import csv
import json
from pathlib import Path
import sys
import numpy as np


def score(path):
    with (path/'labels.csv').open() as f:
        rows=[r for r in csv.DictReader(f) if r['phase']=='near']
    with np.load(path/'frames.npz',allow_pickle=False) as f:
        frames=f['paired_bgr']
    full={r['true_occupied']:int(r['frame']) for r in rows if r['case']=='full'}
    assert np.array_equal(frames[full['0']],frames[full['1']])
    metrics={}
    for name,flip,use_estimate in [('direct',False,False),('stable_with_estimates',False,True),
                                  ('switch_after_five_seconds',True,True)]:
        hits=wrong=missing=estimated=0
        for row in rows:
            prediction=row['fused']
            if use_estimate and prediction=='UNKNOWN' and row.get('estimate'):
                prediction=row['estimate']
                estimated+=1
            truth=int(row['true_occupied'])
            # Counterfactual: the fully obscured object changes without a visible cue.
            if flip and row['case']=='full' and int(row['second'])>=5:
                truth=1-truth
            if prediction not in ('OCCUPIED','AVAILABLE'):
                missing+=1
            elif (prediction=='OCCUPIED')==bool(truth):
                hits+=1
            else:
                wrong+=1
        metrics[name]=dict(total=len(rows),correct=hits,wrong=wrong,unresolved=missing,
                           estimated=estimated,correct_pct=round(100*hits/len(rows),2))
    return metrics


if __name__=='__main__':
    print(json.dumps(score(Path(sys.argv[1])),indent=2))
