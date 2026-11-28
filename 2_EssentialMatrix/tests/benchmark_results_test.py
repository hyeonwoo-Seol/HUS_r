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
    statistics_rows = read(root / 'benchmark_statistics.csv')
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
        stat = next(s for s in statistics_rows if (s['extractor'], s['matcher'], s['repetition']) ==
                    (rep['extractor'], rep['matcher'], rep['repetition']))
        assert int(stat['processed_pairs']) == len(group)
        for field, column in [('keypoints_first', 'mean_keypoints_first'), ('keypoints_second', 'mean_keypoints_second'),
                              ('matches_after', 'mean_matches_after'), ('ransac_inliers', 'mean_ransac_inliers'),
                              ('cheirality_inliers', 'mean_cheirality_inliers')]:
            values = [int(p[field]) for p in group if p[field] != '']
            assert (not stat[column] and not values) or math.isclose(float(stat[column]), statistics.mean(values), abs_tol=1e-5)
        for status, column in [('ok', 'successful_poses'), ('failed', 'failed_poses'), ('', 'not_run_poses')]:
            assert int(stat[column]) == sum(p['pose_status'] == status for p in group)
        for p in group:
            if p['ransac_inliers'] and p['matches_after'] and int(p['matches_after']):
                assert math.isclose(float(p['inlier_ratio']), int(p['ransac_inliers']) / int(p['matches_after']), abs_tol=1e-6)
            if not p['essential_status']:
                assert not p['ransac_inliers'] and not p['pose_status'] and not p['cheirality_inliers']
        for stage in stages:
            assert math.isclose(sum(float(p[stage]) for p in group), float(rep[stage]), abs_tol=0.00001 * len(group))
    assert not groups
    for setup in setups:
        matching = [r for r in repetitions if (r['extractor'], r['matcher']) == (setup['extractor'], setup['matcher'])]
        assert [int(r['repetition']) for r in matching] == list(range(int(setup['repetitions'])))
        sequences = [[p['pair'] for p in pairs if (p['extractor'], p['matcher'], p['repetition']) ==
                      (r['extractor'], r['matcher'], r['repetition'])] for r in matching]
        assert all(sequence == sequences[0] for sequence in sequences)
        summary_stats = [s for s in statistics_rows if (s['extractor'], s['matcher'], s['repetition']) ==
                         (setup['extractor'], setup['matcher'], 'mean')]
        assert len(summary_stats) == 1
        measured_stats = [s for s in statistics_rows if (s['extractor'], s['matcher']) ==
                          (setup['extractor'], setup['matcher']) and s['repetition'] != 'mean']
        for column in ('processed_pairs', 'mean_keypoints_first', 'mean_keypoints_second', 'mean_matches_after',
                       'mean_ransac_inliers', 'mean_cheirality_inliers', 'successful_poses', 'failed_poses', 'not_run_poses'):
            values = [float(s[column]) for s in measured_stats if s[column]]
            assert (not values and not summary_stats[0][column]) or math.isclose(float(summary_stats[0][column]), statistics.mean(values), abs_tol=1e-5)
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
