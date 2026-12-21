"""Read the running preview without opening a camera or persisting frames."""
import argparse
from collections import Counter
import time

import cv2
import numpy as np

from table_pose import Tracker
from table_pose_server import opener


def run(count):
    cv2.setNumThreads(1)
    fast, full = Tracker(), Tracker()
    stats = []
    modes = Counter()
    for _ in range(count):
        start = time.perf_counter()
        with opener.open('http://127.0.0.1:5174/preview/LKZC', timeout=2) as response:
            jpeg = response.read()
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        begin = time.perf_counter()
        tracked, mode = fast.update(image)
        split = time.perf_counter()
        detected, _ = full.update(image, force_full=True)
        end = time.perf_counter()
        stats.append([len(jpeg), (begin-start)*1000, (split-begin)*1000,
                      (end-split)*1000, sum(bool(p) for p in tracked),
                      sum(bool(p) for p in detected)])
        modes[mode] += 1
        time.sleep(.25)
    print('Frames:', count, dict(modes))
    for label, values in zip(('JPEG bytes', 'fetch + decode ms', 'adaptive ms',
                              'full ms', 'IDs adaptive', 'IDs full'), np.array(stats).T):
        print(label, 'mean/p50/p95', np.round([values.mean(), *np.percentile(values,[50,95])], 3))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=70)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('frames must be positive')
    run(args.frames)
