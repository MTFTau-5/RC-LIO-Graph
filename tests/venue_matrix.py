"""Run identical deskewed inputs through rebuilt maps and score outside the estimator."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import itertools
import json
import platform
from pathlib import Path
import subprocess
import numpy as np


SIDES = ('north', 'south', 'east', 'west', 'holdout')


def score(folder, source, side):
    def read(path):
        return np.genfromtxt(path, delimiter=',', skip_header=1, ndmin=2)
    est = read(folder/f'{side}_est.csv')
    audit = read(folder/f'{side}_audit.csv')
    truth = read(source/f'{side}.csv')[est[:, 0].astype(int)]
    survey = read(source/'mapping.csv')
    if not np.array_equal(est[:, 0], audit[:, 0]):
        raise ValueError(f'Window mismatch in {folder}/{side}')
    idx = audit[:, 9:14].astype(int)
    dist = np.linalg.norm(survey[idx, 1:3]-truth[:, None, 1:3], axis=2)
    hit = ((idx >= 0) & (dist <= 1.5)).any(axis=1)
    valid = np.isfinite(est[:, 5])
    cold = (np.cumsum(valid)-valid == 0) & (audit[:, 1] == 1)
    xy = np.linalg.norm(est[:, 5:7]-truth[:, 1:3], axis=1)
    yaw = np.abs(np.rad2deg(np.angle(np.exp(1j*(est[:, 8]-truth[:, 4])))))
    good = valid & (xy <= .25) & (yaw <= 5)
    first = np.flatnonzero(np.convolve(good.astype(int), np.ones(3), mode='valid') == 3)
    wrong = valid & ~good
    p95 = lambda values: round(np.percentile(values[valid], 95), 5) if valid.any() else ''
    # Compare adjacent outputs around each new loop. Exclude first alignment
    # because there is no previous global estimate to compare against.
    post = np.flatnonzero((np.diff(est[:, 3]) > 0) & valid[:-1] & valid[1:])+1
    error = est[:, 5:7]-truth[:, 1:3]
    lateral = np.abs(-np.sin(truth[:, 4])*error[:, 0]+np.cos(truth[:, 4])*error[:, 1])
    peak = lambda v: round(float(np.max(v)), 5) if len(v) else ''
    jump = np.linalg.norm(error[post]-error[post-1], axis=1)
    return [side, len(est), valid.sum(), float(est[first[0], 0]/10) if len(first) else '',
            int(wrong.any()), wrong.sum(), p95(xy), p95(yaw), int(hit.sum()),
            *audit[:, 1:7].sum(axis=0).astype(int), *audit[-1, 7:9].astype(int),
            round(np.percentile(est[:, 4], 99), 2), int(wrong[valid][0]) if valid.any() else '',
            int((cold & hit).sum()), int(cold.sum()), len(post), int(wrong[post].sum()),
            peak(lateral[post-1]), peak(lateral[post]), peak(yaw[post-1]), peak(yaw[post]), peak(jump)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--executable', type=Path, default=Path('build/lixvo_field'))
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--score-only', action='store_true')
    args = parser.parse_args()
    runs = [(*keys, 900, 1, 1) for keys in itertools.product('ABCD', (13, 20, 25), (431, 901))]
    runs += [('A', 13, 901, ms, 1, 1) for ms in (600, 1200)]
    runs += [('A', 13, 901, 900, a, g) for a, g in ((0, 0), (0, 1), (1, 0))]

    def replay(keys):
        group, radius, frames, width, adaptive, guard = keys
        source = args.root/group
        folder = args.root/'-'.join(map(str, keys))
        if not args.score_only:
            folder.mkdir(exist_ok=True)
            for name in (*SIDES, 'mapping'):
                link = folder/f'{name}.bin'
                src = (source/link.name).resolve(strict=True)
                if not link.exists():
                    link.symlink_to(src)
                if not link.samefile(src):
                    raise ValueError(link)
            command = [str(args.executable), str(folder), '6', '.20', '.35', '.45', '5', '1.9',
                       *map(str, (width, radius, frames, adaptive, guard))]
            with (folder/'replay.log').open('w') as log:
                subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT)
        print(folder, flush=True)
        return [[*keys, *score(folder, source, side)] for side in SIDES]

    if not args.score_only:
        meta = dict(platform=platform.platform(), cpu=platform.processor(),
                    revision=subprocess.check_output(['git', 'describe', '--always', '--dirty'], text=True).strip(),
                    criteria='3 windows within 0.25m and 5deg, any violation is false, 43s timeout, top5 radius 1.5m')
        (args.root/'run.json').write_text(json.dumps(meta, indent=2))
    with (args.root/'venue.csv').open('w') as stream, ThreadPoolExecutor(args.jobs) as executor:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow('group range map_frames width adaptive guard side windows valid first_s false_route '
                        'false_windows xy_p95 yaw_p95 top5_hits searches forward_reject reciprocal_reject '
                        'ambiguous gated pending far_in far_kept backend_p99_ms false_initial cold_hits cold_searches '
                        'loop_pairs outside_after_loop lateral_before_m lateral_after_m yaw_before_deg '
                        'yaw_after_deg error_step_m'.split())
        for rows in executor.map(replay, runs):
            writer.writerows(rows)
            stream.flush()


if __name__ == '__main__':
    main()
