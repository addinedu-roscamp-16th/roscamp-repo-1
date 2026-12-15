"""Measure Lab colour changes within the outline of a calibrated seat."""
import cv2
import numpy as np


def working_images(crop, mask, resolution):
    """Resize a seat crop and its outline to "64", "128" or keep the "original" size."""
    if resolution != "original":
        size = (int(resolution), int(resolution))
        crop = cv2.resize(crop, size, interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, size, interpolation=cv2.INTER_NEAREST)
    return crop, mask > 0


def inner(mask, size):
    """Pixels whose size x size neighbourhood is inside the outline and the image."""
    eroded = cv2.erode(mask.astype(np.uint8), np.ones((size, size), np.uint8),
                       borderType=cv2.BORDER_CONSTANT, borderValue=0)
    return eroded > 0


def lab_features(image):
    return cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float64)


class Matcher:
    """Cache the Lab reference and the usable pixels for one seat."""

    def __init__(self, reference_crop, mask, resolution):
        self.resolution = resolution
        self.source_mask = mask
        image, outline = working_images(reference_crop, mask, resolution)
        if min(image.shape[:2]) < 16:
            raise ValueError("좌석 영역이 너무 작아 이 방식으로 비교할 수 없습니다.")
        self.reference = lab_features(image)
        self.valid = inner(outline, 3)

    def compare(self, crop, cell_threshold, brightness_weight=0.2):
        image, _ = working_images(crop, self.source_mask, self.resolution)
        delta = lab_features(image) - self.reference
        delta[..., 0] *= brightness_weight
        distance = np.clip(np.sqrt((delta ** 2).sum(axis=2)) / 255, 0, 1)
        changed = self.valid & (distance >= cell_threshold) & np.isfinite(distance)
        total = int(self.valid.sum())
        return dict(score=100.0 * int(changed.sum()) / total if total else None,
                    mean=float(distance[self.valid].mean()) if total else None,
                    changed=changed)
