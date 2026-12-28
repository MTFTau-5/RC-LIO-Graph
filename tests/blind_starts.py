"""Score the first three global estimates from 200 cold starts per recorded lap."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import numpy as np
from venue_matrix import SIDES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--executable', type=Path, default=Path('build/lixvo_field'))
    parser.add_argument('--jobs', type=int, default=4)
    args = parser.parse_args()
    folder = args.root/'A-13-901-900-1-1'
    output = args.root/'blind_starts'
    output.mkdir(exist_ok=True)

    def run(task):
        side, start = task
        path = output/f'{side}_{start}.csv'
        with path.open('w') as stream:
            subprocess.run([args.executable, '--stress', folder, side, str(start), str(start+25)],
                           stdout=stream, check=True)
        truth = np.loadtxt(args.root/'A'/f'{side}.csv', delimiter=',', skiprows=1)
        estimates = np.loadtxt(path, delimiter=',', ndmin=2) if path.stat().st_size else np.empty((0, 6))
        rows = []
        for i in range(start, start+25):
            offset = i*430//200
            e = estimates[estimates[:, 0] == offset]
            if not len(e):
                rows.append([side, offset, 'timeout', '', '', '', ''])
                continue
            gt = truth[e[:, 2].astype(int)]
            xy = np.linalg.norm(e[:, 3:5]-gt[:, 1:3], axis=1)
            yaw = np.abs(np.rad2deg(np.angle(np.exp(1j*(e[:, 5]-gt[:, 4])))))
            if (xy > .25).any() or (yaw > 5).any():
                result = 'false'
            elif len(e) != 3 or not np.all(np.diff(e[:, 1]) == 3) or e[-1, 1] > 430:
                result = 'timeout'
            else:
                result = 'success'
            rows.append([side, offset, result, e[0, 1]/10, e[-1, 1]/10, round(xy.max(), 6), round(yaw.max(), 6)])
        print(side, start, flush=True)
        return rows

    tasks = [(side, start) for start in range(0, 200, 25) for side in SIDES]
    with ThreadPoolExecutor(args.jobs) as pool, (args.root/'starts.csv').open('w') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow('route offset result first_s last_s max_xy_m max_yaw_deg'.split())
        for rows in pool.map(run, tasks):
            writer.writerows(rows)
            stream.flush()


if __name__ == '__main__':
    main()
