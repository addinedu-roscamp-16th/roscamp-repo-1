"""Training-free change measures between an empty-seat reference and the current crop.

Every method returns a grid of distances in [0, 1] and a grid saying which entries
may be used. The seat score is the share of usable entries at or above the cell
threshold. Features are computed on the whole rectangle (nothing outside the
outline is blacked out, which would draw artificial edges); entries are then
restricted to the outline.

Initial parameters are starting points for trials, not tuned values.
"""
import cv2
import numpy as np

BLOCK = 8              # pixels per block for the block methods (and HOG cell)
MIN_COVERAGE = 0.75    # share of a block that must lie inside the outline
FLAT_STD = 3.0         # grey levels; below this a block has no structure
SSIM_WINDOW = 7

VARIANTS = ("lbp", "hog", "zncc", "ssim", "lab", "hsv")
LABELS = {"rgb": "RGB", "lbp": "LBP", "hog": "HOG", "zncc": "ZNCC", "ssim": "SSIM", "lab": "Lab", "hsv": "HSV"}
CELL_THRESHOLDS = {"lbp": 0.35, "hog": 0.30, "zncc": 0.40, "ssim": 0.50, "lab": 0.05, "hsv": 0.15}


def working_images(crop, mask, resolution):
    """Resize a seat crop and its outline to "64", "128" or keep the "original" size."""
    if resolution != "original":
        size = (int(resolution), int(resolution))
        crop = cv2.resize(crop, size, interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, size, interpolation=cv2.INTER_NEAREST)
    return crop, mask > 0


def grey(image):
    return cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (3, 3), 0)


def inner(mask, size):
    """Pixels whose size x size neighbourhood is inside the outline and the image."""
    eroded = cv2.erode(mask.astype(np.uint8), np.ones((size, size), np.uint8),
                       borderType=cv2.BORDER_CONSTANT, borderValue=0)
    return eroded > 0


def blocks(array):
    """(rows, columns, BLOCK*BLOCK) view of the whole blocks of a 2-D array."""
    rows, columns = array.shape[0] // BLOCK, array.shape[1] // BLOCK
    trimmed = array[:rows * BLOCK, :columns * BLOCK]
    return trimmed.reshape(rows, BLOCK, columns, BLOCK).swapaxes(1, 2).reshape(rows, columns, BLOCK * BLOCK)


def lbp_features(image):
    from skimage.feature import local_binary_pattern
    return local_binary_pattern(grey(image), P=8, R=1, method="uniform").astype(np.uint8)


def lbp_compare(reference, current, mask):
    usable = blocks(inner(mask, 3))
    count = usable.sum(axis=2)
    histograms = []
    for codes in (reference, current):
        cells = blocks(codes)
        histogram = np.stack([((cells == code) & usable).sum(axis=2) for code in range(10)], axis=2)
        histograms.append(histogram / np.maximum(count, 1)[..., None])
    # Total variation distance of two normalised histograms.
    distance = 0.5 * np.abs(histograms[0] - histograms[1]).sum(axis=2)
    return distance, count >= MIN_COVERAGE * BLOCK * BLOCK, BLOCK, BLOCK


def hog_features(image):
    from skimage.feature import hog
    pixels = grey(image).astype(np.float64)
    descriptor = hog(pixels, orientations=9, pixels_per_cell=(BLOCK, BLOCK), cells_per_block=(2, 2),
                     block_norm="L2-Hys", feature_vector=False)
    descriptor = descriptor.reshape(*descriptor.shape[:2], -1)
    dy, dx = np.gradient(pixels)
    cells = blocks(np.hypot(dx, dy)).mean(axis=2)
    energy = (cells[:-1, :-1] + cells[1:, :-1] + cells[:-1, 1:] + cells[1:, 1:]) / 4
    return descriptor, energy


def hog_compare(reference, current, mask):
    (a, energy_a), (b, energy_b) = reference, current
    norms = np.linalg.norm(a, axis=2) * np.linalg.norm(b, axis=2)
    distance = np.clip(1 - (a * b).sum(axis=2) / np.maximum(norms, 1e-12), 0, 1)
    # Block normalisation amplifies sensor noise on flat surfaces.
    flat_a, flat_b = energy_a < FLAT_STD, energy_b < FLAT_STD
    distance[flat_a & flat_b] = 0
    distance[flat_a ^ flat_b] = 1
    cells = blocks(mask).mean(axis=2)
    coverage = (cells[:-1, :-1] + cells[1:, :-1] + cells[:-1, 1:] + cells[1:, 1:]) / 4
    # Each entry is a 2x2-cell window placed every BLOCK pixels.
    return distance, coverage >= MIN_COVERAGE, BLOCK, 2 * BLOCK


def zncc_features(image):
    return grey(image).astype(np.float64)


def zncc_compare(reference, current, mask):
    usable = blocks(mask)
    count = usable.sum(axis=2)
    parts = []
    for image in (reference, current):
        cells = blocks(image) * usable
        centred = (cells - (cells.sum(axis=2) / np.maximum(count, 1))[..., None]) * usable
        parts.append((centred, np.sqrt((centred ** 2).sum(axis=2) / np.maximum(count, 1))))
    (a, std_a), (b, std_b) = parts
    denominator = np.maximum(std_a * std_b * np.maximum(count, 1), 1e-12)
    distance = np.clip(1 - (a * b).sum(axis=2) / denominator, 0, 1)
    flat_a, flat_b = std_a < FLAT_STD, std_b < FLAT_STD
    # One flat and one textured block differ; two flat blocks cannot be correlated.
    distance[flat_a ^ flat_b] = 1
    valid = (count >= MIN_COVERAGE * BLOCK * BLOCK) & ~(flat_a & flat_b)
    return distance, valid, BLOCK, BLOCK


def zncc_whole(reference, current, mask):
    """Correlation over the whole outline, for reference only (None if flat)."""
    a, b = reference[mask], current[mask]
    if a.size < 2 or a.std() < FLAT_STD or b.std() < FLAT_STD:
        return None
    return float(np.mean((a - a.mean()) * (b - b.mean())) / (a.std() * b.std()))


def ssim_features(image):
    return grey(image).astype(np.float64)


def normalise(image, mask):
    """Equal mean and contrast inside the outline; nearly flat images are not stretched."""
    values = image[mask]
    return np.clip((image - values.mean()) * (48 / max(values.std(), 16)) + 128, 0, 255)


def ssim_compare(reference, current, mask):
    from skimage.metrics import structural_similarity
    _, similarity = structural_similarity(normalise(reference, mask), normalise(current, mask),
                                          win_size=SSIM_WINDOW, data_range=255, full=True)
    return np.clip(1 - similarity, 0, 1), inner(mask, SSIM_WINDOW), 1, 1


def lab_features(image):
    return cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float64)


def lab_compare(reference, current, mask, brightness_weight):
    delta = current - reference
    delta[..., 0] *= brightness_weight
    return np.clip(np.sqrt((delta ** 2).sum(axis=2)) / 255, 0, 1), inner(mask, 3), 1, 1


def hsv_features(image):
    return cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2HSV).astype(np.float64)


def hsv_compare(reference, current, mask, brightness_weight):
    hue = np.abs(current[..., 0] - reference[..., 0])
    hue = np.minimum(hue, 180 - hue) / 90  # OpenCV hue is circular over 0..180
    # Hue is meaningless when either pixel is close to grey.
    trust = np.clip((np.minimum(current[..., 1], reference[..., 1]) - 20) / 40, 0, 1)
    saturation = (current[..., 1] - reference[..., 1]) / 255
    value = (current[..., 2] - reference[..., 2]) / 255 * brightness_weight
    distance = np.sqrt((hue * trust) ** 2 + saturation ** 2 + value ** 2)
    return np.clip(distance, 0, 1), inner(mask, 3), 1, 1


FEATURES = dict(lbp=lbp_features, hog=hog_features, zncc=zncc_features, ssim=ssim_features,
                lab=lab_features, hsv=hsv_features)


class Matcher:
    """One variant on one seat; reference features are computed once."""

    def __init__(self, variant, reference_crop, mask, resolution):
        self.variant, self.resolution, self.source_mask = variant, resolution, mask
        image, self.mask = working_images(reference_crop, mask, resolution)
        if min(image.shape[:2]) < 2 * BLOCK:
            raise ValueError("좌석 영역이 너무 작아 이 방식으로 비교할 수 없습니다.")
        self.reference = FEATURES[variant](image)
        if variant == "lab":
            # The outline and blur footprint are fixed for the matcher's lifetime.
            self.lab_valid = inner(self.mask, 3)
            self.lab_total = int(self.lab_valid.sum())

    def score(self, crop, cell_threshold, brightness_weight=0.2):
        """Live path needs only the percentage, not debug masks or the mean."""
        if self.variant != "lab":
            return self.compare(crop, cell_threshold, brightness_weight)["score"]
        if not self.lab_total:
            return None
        if self.resolution != "original":
            side = int(self.resolution)
            crop = cv2.resize(crop, (side, side), interpolation=cv2.INTER_AREA)
        current = lab_features(crop)
        dl, da, db = cv2.split(cv2.subtract(current, self.reference))
        dl *= brightness_weight
        # Keep the same float64 arithmetic and threshold boundary as lab_compare.
        distance = np.sqrt(dl * dl + da * da + db * db) / 255
        changed = np.count_nonzero(self.lab_valid & (distance >= cell_threshold))
        return 100.0 * changed / self.lab_total

    def compare(self, crop, cell_threshold, brightness_weight=0.2):
        """Return score % (None if nothing is comparable), mean distance and changed pixels."""
        image, _ = working_images(crop, self.source_mask, self.resolution)
        current = FEATURES[self.variant](image)
        if self.variant in ("lab", "hsv"):
            function = lab_compare if self.variant == "lab" else hsv_compare
            distance, valid, step, span = function(self.reference, current, self.mask, brightness_weight)
        else:
            function = dict(lbp=lbp_compare, hog=hog_compare, zncc=zncc_compare, ssim=ssim_compare)[self.variant]
            distance, valid, step, span = function(self.reference, current, self.mask)
        changed = valid & (distance >= cell_threshold) & np.isfinite(distance)
        total = int(valid.sum())
        extra = zncc_whole(self.reference, current, self.mask) if self.variant == "zncc" else None
        if step == 1:
            pixels = changed
        else:
            pixels = np.zeros(self.mask.shape, bool)
            offset = (span - step) // 2
            for row, column in zip(*np.nonzero(changed)):
                top, left = row * step + offset, column * step + offset
                pixels[top:top + step, left:left + step] = True
        return dict(score=100.0 * int(changed.sum()) / total if total else None,
                    mean=float(distance[valid].mean()) if total else None,
                    whole_correlation=extra, changed=pixels)
