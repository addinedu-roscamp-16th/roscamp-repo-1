"""C920 Lab second pass using texture, colour and seat geometry."""
from pathlib import Path
import json
import cv2
import numpy as np

MODEL = Path(__file__).with_name("seat_weights.json")


def features(reference, crop, mask):
    valid = cv2.erode(mask, np.ones((5, 5), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0) > 0
    if valid.sum() < 100:
        return None
    def lab(image):
        return cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2LAB)
    delta = lab(crop).astype(np.float32) - lab(reference)
    chroma = np.linalg.norm(delta[:, :, 1:], axis=2)
    strong = (chroma > 20) & valid
    _, _, stats, _ = cv2.connectedComponentsWithStats(strong.astype(np.uint8))
    largest = max(stats[1:, cv2.CC_STAT_AREA], default=0)
    rim = valid & (cv2.erode(valid.astype(np.uint8), np.ones((7, 7), np.uint8)) == 0)
    y, x = np.nonzero(valid)
    radius = np.sqrt(len(x) / np.pi) * .36
    central = (x - x.mean())**2 + (y - y.mean())**2 < radius**2
    core = strong[y[central], x[central]].sum() / max(1, central.sum())
    return np.array([largest / valid.sum(), strong.sum() / valid.sum(),
                     (strong & rim).sum() / max(1, rim.sum()),
                     chroma[valid].mean() / 100,
                     np.abs(delta[:, :, 0][valid]).mean() / 100, core])


def predict(x, weights):
    if x is None or x[0] < .055 or x[2] > .11 or x[5] < .25:
        return False
    z = (x - weights["mean"]) / weights["scale"]
    return bool(z @ weights["coef"] + weights["bias"] > 2.95)


WEIGHTS = json.loads(MODEL.read_text()) if MODEL.exists() else None


def shadow_only(reference, crop, mask):
    """Require a common dimming factor and preserved detail inside the shadow."""
    valid = mask > 0
    ref = reference.astype(np.float32)
    current = crop.astype(np.float32)
    delta = current - ref
    offset = np.median(delta[valid], axis=0)
    if np.abs(offset).max() > 18:
        return False
    base = np.clip(ref + offset, 0, 255)
    dark = valid & ((base - current).mean(axis=2) > 22)
    if not .08 < dark.sum() / valid.sum() < .45:
        return False
    a, b = base[dark], current[dark]
    gain = (a * b).sum() / max(1, (a * a).sum())
    if not .18 < gain < .87 or a.std(axis=0).max() < 4 or b.std(axis=0).max() < 1:
        return False
    # A flat dark object can mimic the average gain, but not local texture.
    texture = a - a.mean(axis=0)
    if (texture * (b - b.mean(axis=0))).sum() < .65 * gain * (texture**2).sum():
        return False
    if np.abs(a * gain - b).mean() > 4:
        return False
    residual = np.minimum(np.abs(current-base).max(axis=2),
                          np.abs(current-base*gain).max(axis=2))
    return (residual[valid] > 14).mean() < .005


def localized_change(reference, crop, mask):
    """Separate compact central objects from intrusions confined to the perimeter."""
    valid = mask > 0
    y, x = np.nonzero(valid)
    cy, cx = y.mean(), x.mean()
    radius = np.sqrt(len(y) / np.pi)
    core = (y-cy)**2 + (x-cx)**2 <= (.55*radius)**2
    if core.mean() < .25:
        return None
    delta = crop.astype(np.float32) - reference
    offset = np.median(delta[valid], axis=0)
    if np.abs(offset).max() > 16:
        return None
    diff = np.abs(delta - offset).max(axis=2)
    changed = (diff > 22) & valid
    if not .08 < changed.sum()/len(y) < .30:
        return None
    count, labels, stats, _ = cv2.connectedComponentsWithStats(changed.astype(np.uint8))
    if count < 2:
        return None
    main = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    rim = cv2.erode(mask, np.ones((5,5), np.uint8), borderType=cv2.BORDER_CONSTANT,
                    borderValue=0) == 0
    component = labels == main
    if stats[main, cv2.CC_STAT_AREA] < .99*changed.sum():
        return None
    contact = np.count_nonzero(component & rim) / len(y)
    if contact > .02 and (diff[y[core], x[core]] > 15).mean() <= .002:
        return "AVAILABLE"
    if contact < .005 and component[y[core], x[core]].mean() > .32:
        # Strong colour evidence, independent of a change in brightness alone.
        if (np.ptp(delta[component], axis=1) > 35).mean() > .75:
            return "OCCUPIED"
    return None


def refine(reference, crop, mask, score, match, reason, confirmed=None):
    if score is None or score < 6 or reason == "ANCHOR_UNCHANGED" or WEIGHTS is None:
        return match, reason
    if score > 90 and crop[mask > 0].std(axis=0).max() < 3:
        return "UNKNOWN", "NO_DETAIL"
    x = features(reference, crop, mask)
    if x is None:
        return match, reason
    if score > 20 and shadow_only(reference, crop, mask):
        return "AVAILABLE", None
    localized = localized_change(reference, crop, mask)
    if localized == "AVAILABLE" and confirmed == "OCCUPIED":
        return "UNKNOWN", "EDGE_OCCLUSION"
    if localized:
        return localized, None
    if match == "OCCUPIED" and x[2] > .18 and x[2] >= x[1]:
        return "UNKNOWN", "EDGE_OCCLUSION"
    if predict(x, WEIGHTS):
        return "OCCUPIED", None
    return match, reason
