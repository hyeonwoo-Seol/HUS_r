#!/usr/bin/env python3
"""Benchmark each configuration in a separate process."""
import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

CONFIGS = ('SIFT_BF', 'ORB_BF', 'ALIKED_BF', 'DISK_BF', 'ALIKED_LightGlue', 'DISK_LightGlue')
FILES = ('performance_pairs.csv', 'performance_repetitions.csv', 'performance_summary.csv', 'initialization.csv', 'benchmark_statistics.csv')


def positive(value):
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError('must be positive')
    return number


def nonnegative(value):
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError('must be nonnegative')
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('executable', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('dataset', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('output', type=lambda p: Path(p).resolve())
    parser.add_argument('models', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('pair_count', type=positive)
    parser.add_argument('--warmups', type=nonnegative, default=1, help='complete warm-up passes (default: 1)')
    parser.add_argument('--repetitions', type=positive, default=10, help='measured passes (default: 10)')
    parser.add_argument('--config', choices=CONFIGS, action='append', help='configuration to run; repeat to select several')
    parser.add_argument('--perf', action='store_true', help='also record whole-process perf instruction counts')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix='run_', dir=args.output))
    print('Results:', run, flush=True)
    combined = {name: [] for name in FILES}
    failed = False
    permitted = False
    if args.perf:
        try:
            permitted = subprocess.run(['perf', 'stat', '-e', 'instructions', '--', 'true'],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
        except FileNotFoundError:
            pass
        if not permitted:
            print('perf instructions unavailable', flush=True)
    for config in dict.fromkeys(args.config or CONFIGS):
        root = run / config
        command = [args.executable, args.dataset, str(root), args.models, str(args.pair_count),
                   '--benchmark', config, str(args.warmups), str(args.repetitions)]
        print('Running', config, flush=True)
        perf_file = run / (config + '.perf.csv')
        if permitted:
            result = subprocess.run(['perf', 'stat', '-x,', '-e', 'instructions', '-o', str(perf_file), '--'] + command)
            if not list(root.rglob('performance_repetitions.csv')):
                print(f'{config}: perf failed; retrying without counters', flush=True)
                perf_file.unlink(missing_ok=True)
                result = subprocess.run(command)
        else:
            result = subprocess.run(command)
        failed |= result.returncode != 0
        files = list(root.rglob('performance_repetitions.csv')) if root.exists() else []
        if len(files) != 1:
            raise RuntimeError(f'{config}: benchmark did not produce results (exit {result.returncode})')
        for name in FILES:
            with (files[0].parent / name).open(newline='') as f:
                combined[name].extend(csv.DictReader(f))
    for name, rows in combined.items():
        with (run / name).open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
