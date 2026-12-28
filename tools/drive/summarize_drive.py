#!/usr/bin/env python3
"""Score a drive CSV against its recorded truth. Keep gaps and clock domains separate."""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np


def read_poses(path):
    groups = {}
    with path.open(newline='') as stream:
        for r in csv.DictReader(stream):
            groups.setdefault(r['source'], []).append((int(r['sample_ns']), float(r['t_s']),
                float(r['xy_m']) * 100, float(r['z_error_m']) * 100, float(r['yaw_deg'])))
    poses = {}
    for source, rows in groups.items():
        poses[source] = np.array(rows, dtype=[('stamp', 'i8'), ('time', 'f8'), ('xy_cm', 'f8'),
                                             ('z_cm', 'f8'), ('yaw_deg', 'f8')])
        if np.any(np.diff(poses[source]['stamp']) <= 0):
            raise ValueError(f'{source} has duplicate or out-of-order timestamps')
    return poses


def score(rows):
    result = dict(samples=len(rows), first_s=rows['time'][0], last_s=rows['time'][-1])
    for name in ('xy_cm', 'z_cm', 'yaw_deg'):
        values = np.abs(rows[name])
        result[name] = dict(mean=values.mean(), median=np.median(values), rmse=np.sqrt(np.mean(values**2)),
                            p95=np.percentile(values, 95), peak=values.max(),
                            peak_s=rows['time'][values.argmax()], final=values[-1])
    return result


def score_status(path, origin_ns):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    reasons = {}
    losses = []
    for i, row in enumerate(rows):
        reason = row['reason']
        reasons[reason] = reasons.get(reason, 0) + 1
        if row['state'] != 'LOST' or (i and rows[i-1]['state'] == 'LOST'):
            continue
        stamp = row['sample_ns']
        event = dict(reason=reason, last_sample_s=None if stamp == 'n/a' else (int(stamp)-origin_ns)*1e-9)
        # Compare controller reception times only. Simulation can pause between sensor samples.
        for key in ('local_valid', 'global_valid'):
            recovered = next((r for r in rows[i+1:] if r[key] == 'true'), None)
            event[key + '_after_s'] = (int(recovered['control_received_ns']) -
                                       int(row['control_received_ns'])) * 1e-9 if recovered else None
        losses.append(event)
    return dict(messages=len(rows), local_valid=sum(r['local_valid'] == 'true' for r in rows),
                global_valid=sum(r['global_valid'] == 'true' for r in rows), reasons=reasons, losses=losses)


def score_log(path, run):
    sections = re.split(r'^--- (\S+) .*? ---$', path.read_text(), flags=re.MULTILINE)
    log = dict(zip(sections[1::2], sections[2::2]))[run]
    loops = [line for line in log.splitlines() if 'LOOP_SUCCESS' in line]
    adjustments = np.array([re.findall(r'(?:support|direction)_var_add=([\d.]+)', line)
                            for line in loops], float).reshape(-1, 2) > 0
    backend = np.array(re.findall(r'backend=([\d.]+)ms', log), float)
    result = dict(loops=len(loops), support=int(adjustments[:, 0].sum()),
                  direction=int(adjustments[:, 1].sum()), both=int(adjustments.all(axis=1).sum()),
                  coarse_confirmations=len(re.findall(r'BTC_COARSE .*confirmed=1', log)),
                  imu_gaps=log.count('FRONTEND_HEALTH LOST reason=imu_gap'))
    if backend.size:
        result.update(windows=len(backend), backend_median_ms=np.median(backend),
                      backend_p95_ms=np.percentile(backend, 95), backend_peak_ms=backend.max())
    sizes = re.findall(r'nodes=(\d+) stable=(\d+) factors=(\d+)', log)
    if sizes:
        result['nodes'], result['stable_triangles'], result['factors'] = map(int, sizes[-1])
    mapping = re.findall(r'mapping distance=([\d.]+)m local_icp=(\d+)', log)
    if mapping:
        result.update(mapping_m=float(mapping[-1][0]), local_icp=int(mapping[-1][1]))
    return result


def plot(poses, report, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, (trend, recovery) = plt.subplots(2, 1, figsize=(11, 5.6), height_ratios=[2, 1],
                                        layout='constrained')
    for ax in (trend, recovery):
        ax.spines[['top', 'right', 'left']].set_visible(False)
        ax.grid(axis='y', alpha=.24)
        ax.set_axisbelow(True)
    for source, label, color in [('local', 'ESKF', '#64748b'), ('global', 'Global iSAM2', '#007c78')]:
        rows = poses[source]
        second = rows['time'].astype(int)
        peak = np.full(second[-1]+1, -np.inf)
        np.maximum.at(peak, second, rows['xy_cm'])
        peak[peak == -np.inf] = np.nan
        trend.plot(peak, color=color, label=label, lw=1.25)
    trend.set(xlim=(0, len(peak)), ylim=(0, None), ylabel='XY error (cm)', xlabel='Simulation time (s)')
    trend.set_title('Peak horizontal error per second of recorded poses', loc='left', weight='bold')
    trend.legend(ncols=2, loc='upper left', frameon=False)
    losses = report['status']['losses']
    x = np.arange(len(losses))
    for offset, key, color in [(-.18, 'local_valid', '#64748b'), (.18, 'global_valid', '#007c78')]:
        bars = recovery.bar(x+offset, [e[key+'_after_s'] if e[key+'_after_s'] is not None else np.nan
                                      for e in losses], .35, color=color, label=key)
        recovery.bar_label(bars, fmt='%.2f', padding=2, fontsize=9)
    recovery.set_xticks(x, [f'Loss {i+1}' for i in x])
    recovery.set_ylabel('Elapsed (s)')
    recovery.margins(y=.28)
    recovery.set_title('From LOST to first valid status at the controller', loc='left', weight='bold')
    recovery.legend(loc='upper left', ncols=2, frameon=False)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='V1.5 run CSV beside its .status.csv and session.log')
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    poses = read_poses(args.csv)
    local, graph = poses['local'], poses['global']
    _, i, j = np.intersect1d(local['stamp'], graph['stamp'], return_indices=True)
    if not i.size:
        parser.error('no shared ESKF and global timestamps')
    origin = int(local['stamp'][0]) - round(local['time'][0]*1e9)
    report = dict(run=f'{args.csv.parent.name}/{args.csv.stem}',
                  all_outputs={key: score(rows) for key, rows in poses.items()},
                  shared=dict(local=score(local[i]), global_pose=score(graph[j])),
                  status=score_status(args.csv.with_suffix('.status.csv'), origin),
                  backend=score_log(args.csv.with_name('session.log'), args.csv.stem))
    for source in ('local', 'global'):
        delta = np.diff(poses[source]['stamp'])
        period = int(np.median(delta))
        report['all_outputs'][source].update(period_ns=period, gaps=int((delta > period).sum()),
                                             longest_interval_s=int(delta.max())*1e-9)
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.plot:
        plot(poses, report, args.plot)


if __name__ == '__main__':
    main()
