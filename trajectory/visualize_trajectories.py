#!/usr/bin/env python3
"""Plot each visual odometry trajectory against its frame range's ground truth."""
import argparse
from pathlib import Path
import sys

import matplotlib
import numpy as np
import pandas as pd

RANGES = {
    '20to29': (20, 29, 'GroundTruth_trajectory.csv'),
    '120to129': (120, 129, 'GroundTruth_120to129_trajectory.csv'),
}
COLUMNS = ['frame_index', 'timestamp', 'status', 'reason', 'center_x', 'center_y', 'center_z',
           'r00', 'r01', 'r02', 'tx', 'r10', 'r11', 'r12', 'ty', 'r20', 'r21', 'r22', 'tz']
CENTERS = ['center_x', 'center_y', 'center_z']


def warn(message):
    print(f'Warning: {message}', file=sys.stderr)


def read_trajectory(path, start, end):
    data = pd.read_csv(path)
    missing_columns = set(COLUMNS) - set(data.columns)
    if missing_columns:
        raise ValueError(f'{path}: missing columns {sorted(missing_columns)}')
    frames = pd.to_numeric(data.frame_index, errors='coerce')
    if frames.isna().any() or not np.isfinite(frames).all() or (frames % 1 != 0).any():
        raise ValueError(f'{path}: frame indices must be finite integers')
    data['frame_index'] = frames.astype(int)
    if data.frame_index.duplicated().any():
        raise ValueError(f'{path}: duplicate frame indices {data.loc[data.frame_index.duplicated(False), "frame_index"].tolist()}')
    if not data.frame_index.between(start, end).all():
        raise ValueError(f'{path}: frame indices outside {start}–{end}')
    data = data.sort_values('frame_index').set_index('frame_index')
    missing = sorted(set(range(start, end + 1)) - set(data.index))
    if missing:
        warn(f'{path}: missing frames {missing}')
    statuses = data.status.fillna('<missing>')
    unexpected = sorted(set(statuses) - {'initial', 'ok'})
    if unexpected:
        warn(f'{path}: excluded status values {unexpected}')
    for column in CENTERS:
        data[column] = pd.to_numeric(data[column], errors='coerce')
    finite = np.isfinite(data[CENTERS]).all(axis=1)
    if not finite.all():
        warn(f'{path}: invalid positions at frames {data.index[~finite].tolist()}')
    data.loc[~(statuses.isin(['initial', 'ok']) & finite), CENTERS] = np.nan
    return data.reindex(range(start, end + 1))


def read_segments(path, start, end, origin):
    data = pd.read_csv(path)
    coords = [f'{prefix}_{axis}' for prefix in ('gt_start', 'estimated_end') for axis in 'xyz']
    required = set(coords + ['start_frame_index', 'end_frame_index', 'pose_status', 'segment_status'])
    if missing := required - set(data.columns):
        raise ValueError(f'{path}: missing columns {sorted(missing)}')
    frames = data[['start_frame_index', 'end_frame_index']].apply(pd.to_numeric, errors='coerce')
    if (not np.isfinite(frames.to_numpy()).all() or (frames % 1 != 0).any().any()
            or not frames.apply(lambda column: column.between(start, end)).all().all()
            or (frames.end_frame_index != frames.start_frame_index + 1).any()):
        raise ValueError(f'{path}: invalid frame pairs for {start}–{end}')
    values = data[coords].apply(pd.to_numeric, errors='coerce').to_numpy(dtype=float)
    valid = (data.pose_status.eq('ok') & data.segment_status.eq('ok')).to_numpy() & np.isfinite(values).all(axis=1)
    if (~valid).any():
        warn(f'{path}: excluded {(~valid).sum()} failed or invalid segments')
    if not valid.any():
        warn(f'{path}: no valid estimated segments were available')
    return values[valid].reshape(-1, 2, 3) - origin


def process_range(input_dir, output_dir, name, start, end, gt_filename, plt, show=False):
    gt_path = input_dir / f'{name}_gt' / gt_filename
    gt = read_trajectory(gt_path, start, end)
    if not np.isfinite(gt.loc[start, CENTERS].to_numpy(dtype=float)).all():
        raise ValueError(f'{gt_path}: initial ground truth position is missing or invalid')
    origin = gt.loc[start, CENTERS].to_numpy(dtype=float)
    trajectories = {}
    for kind, pattern in [('accu', '*_trajectory.csv'), ('indiv', '*_individual_segments.csv')]:
        folder = input_dir / f'{name}_trajectory_{kind}'
        if not folder.is_dir():
            raise FileNotFoundError(f'input directory does not exist: {folder}')
        paths = sorted(folder.glob(pattern))
        if not paths:
            warn(f'{folder}: no matching CSV files')
        for path in paths:
            key = path.stem.removesuffix('_trajectory' if kind == 'accu' else '_individual_segments')
            label = key.replace('_', ' + ')
            if kind == 'indiv':
                estimate = read_segments(path, start, end, origin)
            else:
                estimate = read_trajectory(path, start, end)
                mismatch = estimate.timestamp.notna() & gt.timestamp.notna() & (estimate.timestamp != gt.timestamp)
                if mismatch.any():
                    warn(f'{path}: timestamps differ from ground truth at frames {estimate.index[mismatch].tolist()}')
                unmatched = estimate.timestamp.notna() & gt.timestamp.isna()
                if unmatched.any():
                    warn(f'{path}: no corresponding ground truth at frames {estimate.index[unmatched].tolist()}')
                initial = estimate.loc[start, CENTERS].to_numpy(dtype=float)
                if not np.isfinite(initial).all():
                    warn(f'{path}: cannot compare initial position to ground truth')
                elif not np.allclose(initial, origin, rtol=0, atol=1e-6):
                    warn(f'{path}: initial position differs from ground truth; check coordinate system and units')
                estimate = (estimate[CENTERS] - origin).to_numpy()
            trajectories[(kind, key, label)] = estimate
            print(f'Processing {path} against {gt_path}')
    gt = gt[CENTERS] - origin
    all_centers = pd.DataFrame(np.concatenate([gt.to_numpy(), *(estimate.reshape(-1, 3) for estimate in trajectories.values())]), columns=CENTERS)
    bounds = {}
    for axis in 'xyz':
        values = all_centers[f'center_{axis}'].to_numpy()
        values = values[np.isfinite(values)]
        low, high = values.min(), values.max()
        margin = max((high - low) * 0.05, 0.05)
        bounds[axis] = (low - margin, high + margin)
    for (kind, key, label), estimate in trajectories.items():
        destination = output_dir / name / kind
        destination.mkdir(parents=True, exist_ok=True)
        for plane in ('xy', 'yz', 'xz'):
            x, y = plane
            fig, ax = plt.subplots(figsize=(6, 4))
            ax.plot(gt[f'center_{x}'], gt[f'center_{y}'], color='black', linewidth=1.5, label='Ground Truth')
            if kind == 'accu':
                ax.plot(estimate[:, 'xyz'.index(x)], estimate[:, 'xyz'.index(y)], color='red', linewidth=1.5, label=label)
            else:
                ax.plot([], [], color='red', linewidth=1.5, label=label)
                for segment in estimate:
                    ax.plot(segment[:, 'xyz'.index(x)], segment[:, 'xyz'.index(y)], color='red', linewidth=1.5)
            ax.plot(0, 0, 'o', color='blue', markersize=5, zorder=3)
            if plane == 'xy':
                ax.annotate('Starting Point', (0, 0), xytext=(6, 14), textcoords='offset points')
            else:
                ax.annotate('Starting Point', (0, 0), xytext=(0.02, 1.05),
                            textcoords='axes fraction', va='bottom')
            ax.set(xlabel=f'{x} [m]', ylabel=f'{y} [m]', title=label, xlim=bounds[x], ylim=bounds[y])
            if plane != 'xy':
                ax.set_title(label, pad=25)
            ax.set_aspect('equal', adjustable='box')
            if plane == 'xy':
                ax.legend(loc='upper right')
                fig.tight_layout()
            else:
                fig.tight_layout(rect=(0, 0.16, 1, 1))
                fig.canvas.draw()
                label_bottom = ax.xaxis.label.get_window_extent().y0 / fig.bbox.height
                fig.legend(*ax.get_legend_handles_labels(), loc='upper center', ncols=2,
                           bbox_to_anchor=(0.5, label_bottom - 0.02), borderaxespad=0)
            for extension in ('png', 'pdf', 'svg'):
                fig.savefig(destination / f'{key}_{kind}_{plane}.{extension}', dpi=600,
                            **({'bbox_inches': 'tight'} if plane != 'xy' else {}))
            if not show:
                plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-dir', type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parent / 'trajectory_plots')
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    if not args.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    matplotlib.rcParams.update({'font.family': 'serif', 'font.serif': ['Times New Roman', 'Liberation Serif', 'DejaVu Serif'],
                                'font.size': 11, 'axes.titlesize': 12, 'axes.labelsize': 11,
                                'legend.fontsize': 10, 'svg.fonttype': 'none', 'pdf.fonttype': 42})
    warn('CSV files do not declare coordinate systems or units; matching initial positions do not prove shared coordinates or meters. Verify provenance before publication.')
    for name, (start, end, gt_filename) in RANGES.items():
        process_range(args.input_dir, args.output_dir, name, start, end, gt_filename, plt, args.show)
    if args.show:
        plt.show()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError) as error:
        sys.exit(f'Error: {error}')
