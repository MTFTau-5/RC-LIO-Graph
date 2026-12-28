"""Compare recorded ROS outputs on a shared 10 Hz grid, including missing fixes."""
import argparse
import csv
from pathlib import Path
import numpy as np


def metrics(samples, mask):
    if not mask.any():
        return ['', '', '', '']
    xy, yaw = samples[mask].T
    return [round(x, 5) for x in (np.sqrt(np.mean(xy**2)), np.percentile(xy, 95),
                                np.sqrt(np.mean(yaw**2)), np.percentile(np.abs(yaw), 95))]


def series(folder, side, stream, grid):
    path = folder/f'{side}_{stream}.csv'
    if not path.is_file():
        raise FileNotFoundError(path)
    with path.open() as f:
        next(f)
        if not f.readline():
            return '', np.full((len(grid), 2), np.nan)
    data = np.loadtxt(path, delimiter=',', ndmin=2)
    t = data[:, 0]
    if not np.all(np.diff(t) > 0):
        raise ValueError(f'Nonmonotonic samples in {path}')
    # Interpolate signed position error to avoid bias at zero crossings.
    dx, dy, yaw = (np.interp(grid, t, a) for a in
                   (data[:, 1]-data[:, 4], data[:, 2]-data[:, 5], np.unwrap(np.deg2rad(data[:, 8]))))
    errors = np.column_stack((np.hypot(dx, dy), np.rad2deg(np.angle(np.exp(1j*yaw)))))
    right = np.clip(np.searchsorted(t, grid), 0, len(t)-1)
    left = np.maximum(right-1, 0)
    gap = (t[right]-t[left] > .12) & (np.abs(t[right]-grid) > 1e-8)
    errors[(grid < t[0]) | (grid > t[-1]) | gap] = np.nan
    return round(t[0], 4), errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='graph replay folder with optional lio, eskf, wheels, shadow subfolders')
    args = parser.parse_args()
    names = ['xy_rmse_m', 'xy_p95_m', 'yaw_rmse_deg', 'yaw_p95_deg']
    with (args.root/'scores.csv').open('w') as out:
        writer = csv.writer(out, lineterminator='\n')
        writer.writerow(['side', 'stream', 'mode', 'first_s', 'coverage', 'unavailable_s', *names,
                         'shared_samples', *['shared_'+name for name in names]])
        for side in ('north', 'south', 'east', 'west'):
            grid = np.arange(0, len(np.loadtxt(args.root/f'{side}_truth.csv', delimiter=',')), 20)/200
            modes = {'graph': args.root}
            if side == 'east':
                modes.update({m: args.root/m for m in ('lio', 'eskf', 'wheels', 'shadow') if (args.root/m).is_dir()})
            for stream in ('global', 'local', 'local_opt'):
                group = {k: series(v, side, stream, grid) for k, v in modes.items()
                         if stream != 'local_opt' or k in ('shadow', 'graph')}
                common = np.logical_and.reduce([np.isfinite(e[:, 0]) for _, e in group.values()])
                for name, (first, errors) in group.items():
                    valid = np.isfinite(errors[:, 0])
                    writer.writerow([side, stream, name, first, round(valid.mean(), 5), (~valid).sum()/10,
                                     *metrics(errors, valid), common.sum(), *metrics(errors, common)])


if __name__ == '__main__':
    main()
