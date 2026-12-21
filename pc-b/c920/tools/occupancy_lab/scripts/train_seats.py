"""Train on twelve seat backgrounds and evaluate on four unseen seats."""
from collections import Counter
import json
from pathlib import Path
import cv2
import numpy as np
from algorithms import Matcher
from compare_mode import classify, load_settings
import seat_model
from seat_model import MODEL, features, refine

ROOT = Path(__file__).resolve().parents[1] / "presets/c920_1920x1080/compare"


def examples(numbers, seed, alternate=False):
    settings = load_settings(ROOT)
    rng = np.random.default_rng(seed)
    for number in numbers:
        t = settings.thresholds(number)
        if alternate:
            with np.load(ROOT.parents[2] / "oneview/presets/c920_objects.npz") as data:
                ref = data[sorted(data.files)[number-1]][0]
            h, w = ref.shape[:2]
            mask = np.full((h, w), 255, np.uint8)
        else:
            with np.load(ROOT / "reference" / f"{number}.npz") as data:
                ref = data["crop"]
                points = (data["polygon"] - data["rect"][:2]).astype(np.int32)
            h, w = ref.shape[:2]
            mask = cv2.fillPoly(np.zeros((h, w), np.uint8), [points], 255)
        matcher = Matcher(ref, mask, settings.resolution)
        y, x = np.argwhere(mask).mean(axis=0)
        for i in range(240):
            kind = ("object", "shadow", "shift", "edge")[i % 4]
            crop = ref.astype(float) + rng.normal(0, 3, ref.shape) + rng.uniform(-12, 12)
            size = int(np.sqrt(mask.sum() / 255 * rng.uniform(.10, .35) / np.pi))
            center = (int(x + rng.uniform(-.1,.1)*w), int(y + rng.uniform(-.1,.1)*h))
            if kind == "shift":
                crop = cv2.warpAffine(crop, np.float32([[1,0,rng.integers(-4,5)],
                                                      [0,1,rng.integers(-4,5)]]),
                                      (w,h), borderMode=cv2.BORDER_REFLECT)
            elif kind == "shadow":
                shade = cv2.circle(np.zeros((h,w),np.uint8), center, size, 1, -1)
                crop[shade > 0] *= rng.uniform(.2,.8)
            else:
                if kind == "edge":
                    center = (0 if rng.random() < .5 else w-1, center[1])
                    size = int(1.6*size)
                cv2.ellipse(crop, center, (size, max(1,int(size*rng.uniform(.7,1.3)))),
                            float(rng.uniform(0,180)), 0, 360, rng.integers(0,256,3).tolist(), -1)
            crop = np.clip(crop,0,255).astype(np.uint8)
            score = matcher.score(crop, t.cell_threshold, settings.brightness_weight)
            yield kind, score, ref, crop, mask


def train():
    rows = [(kind, features(ref, crop, mask)) for kind, _, ref, crop, mask in examples(range(1,13), 1218)]
    x = np.stack([r[1] for r in rows])
    y = np.array([r[0] == "object" for r in rows])
    mean, scale = x.mean(0), x.std(0).clip(min=1e-6)
    z = (x - mean) / scale
    coef, bias = np.zeros(x.shape[1]), 0.
    for _ in range(1200):
        error = 1 / (1 + np.exp(-np.clip(z @ coef + bias,-40,40))) - y
        coef -= .3 * (z.T @ error / len(y) + .001 * coef)
        bias -= .3 * error.mean()
    return dict(mean=mean.tolist(), scale=scale.tolist(), coef=coef.tolist(), bias=float(bias))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    weights = train()
    MODEL.write_text(json.dumps(weights, indent=2) + "\n")
    seat_model.WEIGHTS = weights
    previous = json.loads(MODEL.with_name("seat_weights_v1.json").read_text())
    thresholds = load_settings(ROOT).common
    for numbers, seed, alternate in [(range(13,17),18120,False), (range(13,17),28131,False),
                                     (range(1,5),29931,True)]:
        counts = Counter()
        for kind, score, ref, crop, mask in examples(numbers, seed, alternate):
            match, reason = classify(score, None, thresholds)
            before = match
            if reason == "CHANGE_BAND":
                x = features(ref, crop, mask)[:5]
                z = (x - previous["mean"]) / previous["scale"]
                if x[0] >= .08 and x[2] <= .075 and z @ previous["coef"] + previous["bias"] > 2.95:
                    before = "OCCUPIED"
            after = refine(ref, crop, mask, score, match, reason)[0]
            truth = "OCCUPIED" if kind == "object" else "AVAILABLE"
            for version, result in [("v1",before), ("v2",after)]:
                metric = "correct" if result == truth else "hold" if result == "UNKNOWN" else "wrong"
                counts[version, metric] += 1
                counts[version, kind, metric] += 1
        print(seed, "correct / wrong / hold", flush=True)
        for version in ("v1", "v2"):
            for group in ((), ("object",), ("shadow",), ("shift",), ("edge",)):
                print(version, *group, *(counts[(version,*group,m)] for m in ("correct","wrong","hold")), flush=True)
