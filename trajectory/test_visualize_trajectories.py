import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np
import pandas as pd

from visualize_trajectories import COLUMNS, process_range, read_segments, read_trajectory


class TrajectoryValidationTest(unittest.TestCase):
    def test_failed_and_missing_frames_break_lines(self):
        rows = []
        for frame, status in [(20, 'initial'), (21, 'failed'), (23, 'ok')]:
            row = dict.fromkeys(COLUMNS, 0)
            row.update(frame_index=frame, status=status, center_x=frame)
            rows.append(row)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'trajectory.csv'
            pd.DataFrame(rows).to_csv(path, index=False)
            data = read_trajectory(path, 20, 23)
        self.assertTrue(np.isnan(data.loc[21:22, 'center_x']).all())
        self.assertEqual(data.loc[23, 'center_x'], 23)

    def test_individual_segments_are_independent_and_filter_failures(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            gt_folder = root / '20to23_gt'
            accu = root / '20to23_trajectory_accu'
            indiv = root / '20to23_trajectory_indiv'
            for folder in (gt_folder, accu, indiv):
                folder.mkdir()
            rows = []
            for frame in range(20, 24):
                row = dict.fromkeys(COLUMNS, 0)
                row.update(frame_index=frame, timestamp=frame, status='ok', center_x=10 + frame - 20)
                rows.append(row)
            pd.DataFrame(rows).to_csv(gt_folder / 'gt.csv', index=False)
            segments = []
            for frame, status in [(20, 'ok'), (21, 'failed'), (22, 'ok')]:
                segments.append(dict(start_frame_index=frame, end_frame_index=frame + 1,
                                     pose_status=status, segment_status=status,
                                     gt_start_x=10 + frame - 20, gt_start_y=0, gt_start_z=0,
                                     estimated_end_x=20 + frame - 20, estimated_end_y=1, estimated_end_z=2))
            pd.DataFrame(segments).to_csv(indiv / 'new_method_individual_segments.csv', index=False)
            plots = {}
            def capture(fig, path, **kwargs):
                if path.suffix == '.png':
                    plots[path.stem] = [list(line.get_xdata()) for line in fig.axes[0].lines]
            with patch('matplotlib.figure.Figure.savefig', capture):
                process_range(root, root / 'out', '20to23', 20, 23, 'gt.csv', plt)
            self.assertEqual(len(plots), 3)
            lines = plots['new_method_indiv_xy']
            self.assertEqual(lines[2:4], [[0, 10], [2, 12]])
            self.assertEqual(len(lines), 5)  # ground truth, legend, two segments, start marker

    def test_no_valid_segments_warns(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'empty.csv'
            pd.DataFrame([dict(start_frame_index=20, end_frame_index=21, pose_status='failed',
                               segment_status='failed', gt_start_x=0, gt_start_y=0, gt_start_z=0,
                               estimated_end_x=1, estimated_end_y=1, estimated_end_z=1)]).to_csv(path, index=False)
            with patch('visualize_trajectories.warn') as warning:
                segments = read_segments(path, 20, 21, np.zeros(3))
            self.assertEqual(segments.shape, (0, 2, 3))
            self.assertTrue(any('no valid estimated segments' in str(call) for call in warning.call_args_list))

    def test_planes_use_correct_coordinates_and_shared_limits(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            folder = root / '20to21_trajectory_accu'
            folder.mkdir()
            (root / '20to21_trajectory_indiv').mkdir()
            gt_folder = root / '20to21_gt'
            gt_folder.mkdir()
            for name, distance in [('GroundTruth_20to21', 1), ('A', 2), ('B', 3)]:
                rows = []
                for frame, offset in [(20, 0), (21, distance)]:
                    row = dict.fromkeys(COLUMNS, 0)
                    row.update(frame_index=frame, timestamp=frame, status='ok',
                               center_x=10 + offset, center_y=20 + 2 * offset, center_z=30 + 3 * offset)
                    rows.append(row)
                pd.DataFrame(rows).to_csv((gt_folder if name.startswith('GroundTruth') else folder) / f'{name}_trajectory.csv', index=False)
            plots = {}
            def capture(fig, path, **kwargs):
                if path.suffix == '.png':
                    ax = fig.axes[0]
                    plots[path.stem] = (ax.get_xlabel(), ax.get_ylabel(), ax.get_xlim(), ax.get_ylim(),
                                        ax.get_aspect(), list(ax.lines[1].get_ydata()))
                    fig.canvas.draw()
                    renderer = fig.canvas.get_renderer()
                    if path.stem.endswith('_xy'):
                        self.assertIsNotNone(ax.get_legend())
                        self.assertFalse(fig.legends)
                    else:
                        self.assertIsNone(ax.get_legend())
                        legend = fig.legends[0]
                        box = legend.get_window_extent(renderer)
                        self.assertEqual(legend._ncols, 2)
                        self.assertGreaterEqual(box.y0, 0)
                        self.assertLess(box.y1, ax.xaxis.label.get_window_extent(renderer).y0)
                        self.assertLess(box.y1, ax.get_window_extent(renderer).y0)
                        self.assertFalse(box.overlaps(ax.texts[0].get_window_extent(renderer)))
            with patch('matplotlib.figure.Figure.savefig', capture):
                process_range(root, root / 'out', '20to21', 20, 21, 'GroundTruth_20to21_trajectory.csv', plt)
        self.assertEqual(len(plots), 6)
        for plane in ('xy', 'yz', 'xz'):
            a, b = (plots[f'{method}_accu_{plane}'] for method in ('A', 'B'))
            self.assertEqual(a[:2], (f'{plane[0]} [m]', f'{plane[1]} [m]'))
            self.assertEqual(a[2:5], b[2:5])
            self.assertEqual(a[4], 1)
            self.assertEqual(a[5], [0, {'y': 4, 'z': 6}[plane[1]]])


if __name__ == '__main__':
    unittest.main()
