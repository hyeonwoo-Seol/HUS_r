#!/usr/bin/env python3
"""Run each configuration in its own process and collect perf instructions if permitted."""
import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

CONFIGS = ('SIFT_BF', 'ORB_BF', 'ALIKED_BF', 'DISK_BF', 'ALIKED_LightGlue', 'DISK_LightGlue')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('executable', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('dataset', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('output', type=lambda p: Path(p).resolve())
    parser.add_argument('models', type=lambda p: str(Path(p).resolve()))
    parser.add_argument('pair_count', type=int)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    try:
        permitted = subprocess.run(['perf', 'stat', '-e', 'instructions', '--', 'true'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    except FileNotFoundError:
        permitted = False
    if not permitted:
        print('perf instructions unavailable; recording wall-clock times only', flush=True)
    pairs, summaries = [], []
    failed = False
    with tempfile.TemporaryDirectory(prefix='vo_benchmark_') as tmp:
        for config in CONFIGS:
            root = Path(tmp) / config
            command = [args.executable, args.dataset, str(root), args.models, str(args.pair_count), '--benchmark', config]
            perf_file = Path(tmp) / (config + '.perf')
            if permitted:
                command = ['perf', 'stat', '-x,', '-e', 'instructions', '-o', str(perf_file), '--'] + command
            print('Running', config, flush=True)
            result = subprocess.run(command)
            # Retry without perf if counters became unavailable before the program started.
            files = list(root.rglob('performance_summary.csv')) if root.exists() else []
            if permitted and not files:
                print(f'{config}: perf failed; retrying without counters', flush=True)
                perf_file.unlink(missing_ok=True)
                result = subprocess.run(command[command.index('--') + 1:])
                files = list(root.rglob('performance_summary.csv')) if root.exists() else []
            failed |= result.returncode != 0
            # The application stores individual-mode results in this subdirectory.
            if len(files) != 1:
                raise RuntimeError(f'{config}: benchmark did not produce a summary (exit {result.returncode})')
            with files[0].open(newline='') as f:
                rows = list(csv.DictReader(f))
            if len(rows) != 1:
                raise RuntimeError(f'{config}: expected one summary row')
            row = rows[0]
            if permitted and perf_file.exists():
                with perf_file.open(newline='') as f:
                    for fields in csv.reader(f):
                        if len(fields) >= 3 and fields[2].strip() == 'instructions' and fields[0].strip().isdigit():
                            row['cpu_instructions'] = fields[0].strip()
                            row['measurement_method'] += '; perf stat instructions'
                            row['measurement_scope'] += '; instructions: entire process including all threads, loading and output'
                            break
            summaries.append(row)
            with (files[0].parent / 'performance_pairs.csv').open(newline='') as f:
                config_pairs = list(csv.DictReader(f))
            if (len(config_pairs) != int(row['processed_pairs']) or
                    sum(pair['status'] == 'ok' for pair in config_pairs) != int(row['successful_pairs']) or
                    sum(pair['status'] == 'failed' for pair in config_pairs) != int(row['failed_pairs'])):
                raise RuntimeError(f'{config}: inconsistent performance counts')
            pairs.extend(config_pairs)
    for filename, rows in [('performance_pairs.csv', pairs), ('performance_summary.csv', summaries)]:
        with (args.output / filename).open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
