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
        self.total = np.count_nonzero(self.valid)

    def _changes(self, crop, cell_threshold, brightness_weight):
        image = crop
        if self.resolution != "original":
            size = int(self.resolution)
            image = cv2.resize(crop, (size, size), interpolation=cv2.INTER_AREA)
        delta = lab_features(image) - self.reference
        delta[..., 0] *= brightness_weight
        distance = np.clip(np.sqrt((delta ** 2).sum(axis=2)) / 255, 0, 1)
        changed = self.valid & (distance >= cell_threshold) & np.isfinite(distance)
        return distance, changed

    def _percentage(self, changed):
        return 100.0 * np.count_nonzero(changed) / self.total if self.total else None

    def score(self, crop, cell_threshold, brightness_weight=0.2):
        """Skip mean distance and diagnostic output for live decisions."""
        _, changed = self._changes(crop, cell_threshold, brightness_weight)
        return self._percentage(changed)

    def compare(self, crop, cell_threshold, brightness_weight=0.2):
        distance, changed = self._changes(crop, cell_threshold, brightness_weight)
        return dict(score=self._percentage(changed),
                    mean=float(distance[self.valid].mean()) if self.total else None,
                    changed=changed)
