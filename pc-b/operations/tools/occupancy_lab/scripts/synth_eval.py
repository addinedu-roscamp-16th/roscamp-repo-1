"""Offline C920 training / validation / held-out replay. Never writes live settings."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from algorithms import Matcher
from compare_mode import Judge, Thresholds, classify, load_reference, load_settings, seat_mask
from project_mode import SeatMonitor, MEAN_CHANNELS
from synth_input import composite, parameters, read_plan, snapshot_hash


def candidate_points(seat):
    mask = seat.comparison_mask
    dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    x0,y0,x1,y1 = seat.rect
    points = []
    for top,left in [(0,0),(0,32),(32,0),(32,32)]:
        box = dist[top:top+32,left:left+32]
        if box.max() < 3:
            continue
        y,x = np.unravel_index(box.argmax(),box.shape)
        points.append((x0+int((left+x+.5)*(x1-x0)/64), y0+int((top+y+.5)*(y1-y0)/64)))
    return points


def measure(seat, ref, rows, plan, points, sprites, native, settings):
    x0,y0,x1,y1 = seat.rect
    local = replace(seat,rect=(0,0,x1-x0,y1-y0),
                    polygon=tuple((x-x0,y-y0) for x,y in seat.polygon),
                    anchors=tuple((x-x0,y-y0) for x,y in seat.anchors))
    matchers = [Matcher('lab',ref,seat_mask(seat),res) for res in ('128','64')]
    disks = [seat.anchor_mask(p)>0 for p in points]
    features,cache = [],{}
    for i,row in enumerate(rows):
        actor = row['actor']
        seed,phase = parameters(plan,seat.number,actor,i)
        key = (actor,phase)
        if key not in cache:
            image = composite(ref,actor,seed,phase,sprites)
            scores = [m.compare(image,settings.common.cell_threshold,settings.brightness_weight)['score']
                      for m in matchers]
            if scores != [m.score(image,settings.common.cell_threshold,settings.brightness_weight)
                          for m in matchers]:
                raise ValueError(f'Fast Lab score mismatch: {seat.name} {key}')
            patch = local.sample(image)
            local.measure(patch)
            delta = cv2.transform(cv2.absdiff(patch,seat.empty),MEAN_CHANNELS).reshape(64,64)
            extra = [bool(np.mean(delta[mask]>=seat.pixel_delta)>=.5) for mask in disks]
            cache[key] = (scores,local.anchor_hit,extra)
            native.setdefault(actor, (ref,image))
        features.append(cache[key])
    return features,len(cache)


def choose_points(items, options):
    # Preserve installed anchors. Only propose points on seats without any.
    chosen = {}
    for name,points in options.items():
        if not points:
            continue
        pairs = [(r['expected']=='OCCUPIED',f[2]) for s,rows,features in items if name==s
                 for r,f in zip(rows,features)]
        yes = np.array([p[0] for p in pairs])
        hits = np.asarray([p[1] for p in pairs])
        quality = hits[yes].mean(0)-hits[~yes].mean(0)
        best = int(quality.argmax())
        if quality[best]>.5:
            chosen[name]=best
    return chosen


def replay(items,config,chosen,writer=None):
    resolution,low,high,enter,leave,extra = config
    limits = Thresholds(cell_threshold=.05,empty_max=low,occupied_min=high)
    idx = 0 if resolution=='128' else 1
    positives = negatives = fp = fn = tp = tn = held = pending = 0
    for seat,rows,features in items:
        judge=Judge()
        for row,(scores,hit,points) in zip(rows,features):
            if extra and seat in chosen:
                hit=points[chosen[seat]]
            match,reason=classify(scores[idx],hit,limits)
            status=judge.update(match,reason,int(row['ms'])/1000,enter,leave)
            occ=row['expected']=='OCCUPIED'
            positives+=occ
            negatives+=not occ
            # A held confirmation has no new evidence and cannot be sent.
            if reason or status=='UNKNOWN':
                held+=1
            elif status.startswith('PENDING'):
                pending+=1
            elif status=='OCCUPIED':
                tp+=occ
                fp+=not occ
            else:
                tn+=not occ
                fn+=occ
            if writer:
                writer.writerow([row['clip'],row['frame'],seat,row['case'],row['expected'],
                                 round(scores[idx],3),hit,status,reason or ''])
    count=positives+negatives
    assert tp+tn+fp+fn+pending+held==count
    return dict(n=count,tp=tp,tn=tn,fp=fp,fn=fn,hold=held,pending=pending,
                precision=tp/(tp+fp) if tp+fp else None, recall=tp/positives if positives else None,
                coverage=(tp+tn+fp+fn)/count,
                loss=(5*(fp+fn)+held+pending)/count)


def run(folder,output,sprites=None):
    cv2.setNumThreads(1)
    preset=Path(__file__).resolve().parents[1]/'presets/c920_1920x1080'
    settings=load_settings(preset/'compare')['lab']
    if settings.seats or not settings.anchors or settings.resolution!='128' or settings.common.cell_threshold!=.05:
        raise ValueError('Review changed Lab settings before comparing')
    monitor=SeatMonitor(preset,(1920,1080))
    seats={'T'+s.name.split()[-1]:s for s in monitor.seats.values()}
    groups,clips=read_plan(folder,seats)
    ref={k:load_reference(preset/'compare',s) for k,s in seats.items()}
    if any(a is None for a in ref.values()):
        raise ValueError('Empty reference missing')
    options={k:candidate_points(s) if not s.anchors else [] for k,s in seats.items()}
    data={s:[] for s in ('train','val','test')}
    samples={}
    count=0
    start=perf_counter()
    for key,rows in groups.items():
        name=key[1]
        features,n=measure(seats[name],ref[name],rows,clips[key],options[name],sprites,samples,settings)
        data[clips[key]['split']].append((name,rows,features))
        count+=n
    print('Scored',count,'key crops in',round(perf_counter()-start,2),'s',flush=True)
    chosen=choose_points(data['train'],options)
    output.mkdir(parents=True,exist_ok=True)
    for actor,(empty,image) in samples.items():
        cv2.imwrite(str(output/(actor+'.png')),np.hstack([empty,image]))
    baseline=('128',settings.common.empty_max,settings.common.occupied_min,
              monitor.enter_seconds,monitor.leave_seconds,False)
    grid=[(res,lo,hi,enter,leave,anchor)
          for res in ('128','64') for lo,hi in [(15,25),(20,25),(20,30),(25,35),(30,40)]
          for enter,leave in [(4,12),(3,10),(5,12)] for anchor in (False,True)]
    ranked=[(c,replay(data['val'],c,chosen)) for c in grid]
    best=min(ranked,key=lambda p:(p[1]['loss'],p[1]['fp']+p[1]['fn'],int(p[0][0])))[0]
    result=dict(source='isaac_sprites' if sprites else 'cpu_3d', hashes=snapshot_hash(folder),
                key_crops=count, total_frames=sum(len(rows) for rows in groups.values()),
                fields=['resolution','empty_max','occupied_min','enter_s','leave_s','extra_anchors'],
                candidate_points={k:options[k][j] for k,j in chosen.items()},
                selection='minimum validation (5*(fp+fn)+hold+pending)/n, errors, resolution',
                baseline=baseline,selected=best, live_applied=False)
    for name,cfg in [('baseline',baseline),('selected',best)]:
        with (output/(name+'.csv')).open('w',newline='') as stream:
            w=csv.writer(stream)
            w.writerow('clip frame seat case expected lab_score anchor_hit status hold_reason'.split())
            result[name+'_metrics']={k:replay(items,cfg,chosen,w) for k,items in data.items()}
    base = result['baseline_metrics']['test']
    candidate = result['selected_metrics']['test']
    result['regressions'] = [metric for metric in ('fp','fn','precision','recall','coverage')
                             if candidate[metric] is None or base[metric] is None or
                             (candidate[metric] > base[metric] if metric in ('fp','fn')
                              else candidate[metric] < base[metric])]
    result['requires_real_validation'] = True
    result['score_equivalence_checks'] = 2*count
    result['validation_grid']=ranked
    (output/'report.json').write_text(json.dumps(result,indent=2))
    print(baseline,best,result['baseline_metrics']['test'],result['selected_metrics']['test'])


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--sprites',type=Path)
    args=parser.parse_args()
    run(args.folder,args.output,args.sprites)
