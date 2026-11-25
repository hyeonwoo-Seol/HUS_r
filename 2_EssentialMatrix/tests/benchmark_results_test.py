#!/usr/bin/env python3
"""Validate a benchmark run directory against its per-pair measurements."""
import csv
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


def read(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def check(root):
    pairs = read(root / 'performance_pairs.csv')
    repetitions = read(root / 'performance_repetitions.csv')
    summaries = read(root / 'performance_summary.csv')
    setups = read(root / 'initialization.csv')
    stages = ('extract_first_ms', 'extract_second_ms', 'match_ms', 'essential_ms',
              'pose_ms', 'scale_ms', 'accumulation_ms', 'total_algorithm_ms')
    groups = defaultdict(list)
    for pair in pairs:
        groups[(pair['extractor'], pair['matcher'], pair['repetition'])].append(pair)
    for rep in repetitions:
        group = groups.pop((rep['extractor'], rep['matcher'], rep['repetition']))
        assert len(group) == int(rep['processed_pairs'])
        assert sum(p['status'] == 'ok' for p in group) == int(rep['successful_pairs'])
        assert sum(p['status'] == 'failed' for p in group) == int(rep['failed_pairs'])
        for stage in stages:
            assert math.isclose(sum(float(p[stage]) for p in group), float(rep[stage]), abs_tol=0.00001 * len(group))
    assert not groups
    for setup in setups:
        matching = [r for r in repetitions if (r['extractor'], r['matcher']) == (setup['extractor'], setup['matcher'])]
        assert [int(r['repetition']) for r in matching] == list(range(int(setup['repetitions'])))
        sequences = [[p['pair'] for p in pairs if (p['extractor'], p['matcher'], p['repetition']) ==
                      (r['extractor'], r['matcher'], r['repetition'])] for r in matching]
        assert all(sequence == sequences[0] for sequence in sequences)
        for stage in stages:
            values = [float(r[stage]) for r in matching]
            rows = [s for s in summaries if (s['extractor'], s['matcher'], s['stage']) ==
                    (setup['extractor'], setup['matcher'], stage)]
            assert len(rows) == 1 and int(rows[0]['repetitions']) == len(values)
            for key, value in [('mean_ms', statistics.mean(values)), ('median_ms', statistics.median(values)),
                               ('min_ms', min(values)), ('max_ms', max(values)), ('stddev_ms', statistics.pstdev(values))]:
                assert math.isclose(float(rows[0][key]), value, abs_tol=0.00001)
    assert len(summaries) == len(setups) * len(stages)
    print(f'Validated {len(setups)} configurations, {len(repetitions)} repetitions, {len(pairs)} pairs')


if __name__ == '__main__':
    check(Path(sys.argv[1]))
