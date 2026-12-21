"""Collect completed offline suites only, keeping stage 3 evidence unchanged."""
from collections import Counter
import json
from pathlib import Path
import sys

SUITES = dict(named=17, cell=14, transfer=1, legacy=4, diagnostics=29, loss=2, smoke=10,
              transition=3, graph_loss=1)


def collect(root):
    rows, observations = [], []
    for suite, count in SUITES.items():
        lines = (root/f'{suite}.log').read_text().splitlines()
        data = [dict(json.loads(line[7:]), suite=suite) for line in lines
                if line.startswith('RESULT ')]
        if len(data) != count or f'COMPLETED {suite} {count}' not in lines:
            raise ValueError(f'incomplete suite: {suite}')
        observations.extend(line for line in lines if line.startswith(
            ('LOSS ', 'TOPIC ', 'MODEL ', 'CONCURRENT ')))
        rows.extend(data)
    return dict(summary=Counter(row['result'] for row in rows),
                observations=observations, results=rows)


if __name__ == '__main__':
    print(json.dumps(collect(Path(sys.argv[1])), ensure_ascii=False, indent=2))
