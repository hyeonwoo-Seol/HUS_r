import csv
import math
from pathlib import Path

root = Path(__file__).resolve().parent.parent
reference = root / 'vo_results_20to29/SIFT_BF_trajectory.csv'
source = root / '../dataset/Mapping_GangnamStation_B2/B2/release/mapping/sensors/trajectories.txt'
output = root / 'vo_results_20to29/GroundTruth_trajectory.csv'

with reference.open(newline='') as f:
    frames = list(csv.DictReader(f))
assert [int(row['frame_index']) for row in frames] == list(range(120, 130))
timestamps = {row['timestamp'] for row in frames}
assert len(timestamps) == len(frames)
poses = {}
with source.open(newline='') as f:
    for row in csv.reader(line for line in f if not line.startswith('#')):
        row = [value.strip() for value in row]
        if row[1] != '40029628_02' or row[0] not in timestamps:
            continue
        assert row[0] not in poses
        qw, qx, qy, qz, tx, ty, tz = map(float, row[2:])
        norm = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
        assert math.isfinite(norm) and abs(norm - 1) <= 1e-5
        assert all(math.isfinite(t) for t in (tx, ty, tz))
        w, x, y, z = (q / norm for q in (qw, qx, qy, qz))
        rotation = (
            (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
            (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
            (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
        )
        t = (tx, ty, tz)
        center = [-sum(rotation[i][j] * t[i] for i in range(3)) for j in range(3)]
        poses[row[0]] = center + [value for r, v in zip(rotation, t) for value in (*r, v)]
assert poses.keys() == timestamps
with output.open('w', newline='') as f:
    writer = csv.writer(f)
    writer.writerow(['frame_index', 'timestamp', 'status', 'reason', 'center_x', 'center_y', 'center_z',
                     'r00', 'r01', 'r02', 'tx', 'r10', 'r11', 'r12', 'ty', 'r20', 'r21', 'r22', 'tz'])
    for i, frame in enumerate(frames):
        writer.writerow([frame['frame_index'], frame['timestamp'], 'initial' if i == 0 else 'ok', '',
                         *[format(value, '.17g') for value in poses[frame['timestamp']]]])
print(output)
