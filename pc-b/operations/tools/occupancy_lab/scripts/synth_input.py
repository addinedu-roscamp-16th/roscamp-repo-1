"""Produce reproducible seat crops over actual C920 empty references, offline."""
import csv
import hashlib
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

from synth_scene import geometry


def read_plan(folder, seats):
    groups = defaultdict(list)
    with (folder / 'expected.csv').open(encoding='utf-8-sig', newline='') as src:
        for row in csv.DictReader(src):
            groups[row['clip'], row['seat']].append(row)
    clips = {}
    with (folder / 'clips.csv').open(encoding='utf-8-sig', newline='') as src:
        for item in csv.DictReader(src):
            key = item['clip'], item['seat']
            if key in clips or item['seat'] not in seats:
                raise ValueError(key)
            clips[key] = item
    if len(clips) != 480 or set(clips) != set(groups):
        raise ValueError('Expected 30 clips x 16 seats')
    split_of = {}
    for key, rows in groups.items():
        plan = clips[key]
        if len(rows) != 200 or split_of.setdefault(key[0], plan['split']) != plan['split']:
            raise ValueError(key)
        for i, r in enumerate(rows):
            expected = 'OCCUPIED' if r['actor'] in ('seated','lean') else 'AVAILABLE'
            if (r['case'] != plan['case'] or r['split'] != plan['split']
                    or r['expected'] != expected or int(r['frame']) != i
                    or int(r['ms']) != i*100 or r['source']!='SIM'):
                raise ValueError((key,i))
    if len(split_of)!=30 or set(split_of.values())!={'train','val','test'}:
        raise ValueError('Bad split')
    return groups, clips


def render_cpu(parts, side=128):
    # Orthographic rays along -Z. Each primitive contributes its closest surface.
    y, x = np.mgrid[:side,:side].astype(np.float32)
    x, y = (x+.5)/side-.5, .5-(y+.5)/side
    z = np.full(x.shape, -np.inf, np.float32)
    pixels = np.zeros((side,side,4), np.uint8)
    for shape,(cx,cy,cz),(rx,ry,rz),color in parts:
        u,v = (x-cx)/rx, (y-cy)/ry
        if shape == 'sphere':
            inside = u*u+v*v <= 1
            t = np.sqrt(np.maximum(0,1-u*u-v*v))
            depth = cz + rz*t
            nx,ny,nz = u/rx,v/ry,t/rz
            norm = np.maximum(np.sqrt(nx*nx+ny*ny+nz*nz),1e-6)
            light = .50 + .53*np.maximum(0,(-.48*nx+.44*ny+.76*nz)/norm)
        else:
            inside = (abs(u)<=1) & (abs(v)<=1)
            depth = np.full_like(z,cz+rz)
            light = np.full_like(z,.95)
        visible = inside & (depth>z)
        z[visible] = depth[visible]
        pixels[visible,:3] = np.clip(light[visible,None]*np.array(color[::-1]),0,255)
        pixels[visible,3] = 255
    return pixels


def sprite_id(actor, seed, phase):
    if actor != 'passer':
        phase = 0
    return f'{actor}_{seed}_{phase:02d}.png'


def composite(reference, actor, seed, phase, sprites=None):
    h,w = reference.shape[:2]
    rng = np.random.default_rng(seed + phase*7919)
    crop = reference
    if actor=='shifted':
        # Stress test for misalignment, not a simulated chair trajectory.
        dx = round(w*(.06+.025*(seed%6)))
        crop = cv2.warpAffine(reference, np.float32([[1,0,dx],[0,1,dx//2]]),
                              (w,h),borderMode=cv2.BORDER_REFLECT)
    if actor in ('seated','lean','passer','bag'):
        if sprites is None:
            sprite = render_cpu(geometry(actor,seed,phase))
        else:
            filename = sprites/sprite_id(actor,seed,phase)
            sprite = cv2.imread(str(filename),cv2.IMREAD_UNCHANGED)
            if sprite is None or sprite.ndim!=3 or sprite.shape[2]!=4:
                raise ValueError(f'No valid RGBA rendering: {filename}')
        rgba = cv2.resize(sprite,(w,h),interpolation=cv2.INTER_AREA)
        alpha = rgba[:,:,3:]/255.
        crop = (reference*(1-alpha)+rgba[:,:,:3]*alpha).astype(np.uint8)
    gain = 1 + .035*np.sin(phase*1.4+seed)
    if actor=='lighting':
        gain += .29*np.cos(phase*.9)
    noise = rng.normal(0,1.5,(h,w,1))
    return np.clip(crop*gain+noise,0,255).astype(np.uint8)


def parameters(item, seat_no, actor, frame):
    seed = int(item['seed'])*100 + seat_no
    # A limited number of key poses; durations are still replayed at 10 Hz.
    phase = frame - int(item['switch_frame']) + 10 if actor=='passer' else (frame//10)%8
    return seed,phase


def snapshot_hash(folder):
    return {name: hashlib.sha256((Path(folder)/name).read_bytes()).hexdigest()
            for name in ('expected.csv','clips.csv','rois.json')}
