"""Paired phase perturbations for coarse registration and loop covariance tuning."""
import argparse
import hashlib
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
import struct
import subprocess

import numpy as np
import pandas as pd

from score_ablation import errors, rms, save, SIDES, stats, truth_series


PHASES = (0, 1, 2)
GRIDS = ('grid', 'split')


def inputs(root, phase):
    # Keep all three integration phases on the original sensor time axis.
    dest = root/str(phase)/'input'
    dest.mkdir(parents=True, exist_ok=True)
    for route in ('mapping', *SIDES):
        raw = (root/'graph'/f'{route}.scans').read_bytes()
        pos = 0
        for _ in range(phase):
            count, = struct.unpack_from('<I', raw, pos+8)
            pos += 68+12*count
        (dest/f'{route}.scans').write_bytes(raw[pos:])


def run(root, phases, arms, jobs, scales):
    def replay(pair):
        phase, name = pair
        folder = root/str(phase)
        cmd = ['build/lixvo_ablation', folder/'input', folder/name, name]
        if name in ('tuned', 'weighted'):
            cmd.extend(map(str, scales))
        print(root.name, phase, name, flush=True)
        subprocess.run(cmd, check=True)

    for phase in phases:
        inputs(root, phase)
    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(replay, product(phases, arms)))


def evaluate(root, arms, scales):
    sample = truth_series(root)
    rows = []
    for phase in PHASES:
        timestamps = None
        for arm in arms:
            poses = pd.read_csv(root/str(phase)/arm/'poses.csv')
            base = poses[poses.weight == 'full'].reset_index(drop=True)
            if timestamps is None:
                timestamps = base[['route', 't']]
            assert timestamps.equals(base[['route', 't']])
            assert set(base.route) == {'mapping', *SIDES}
            for route, g in base.groupby('route'):
                base.loc[g.index, ['gt_x', 'gt_y', 'gt_yaw']] = sample(route, g.t.to_numpy())
            for weight, block in poses.groupby('weight', sort=False):
                d = block.reset_index(drop=True)
                keys = ['route', 't', 'i', 'j', 'valid', 'key', 'kind', 'zx', 'zy', 'zyaw']
                assert d[keys].equals(base[keys])
                if weight == 'all':
                    xyz = ['x', 'y', 'z', 'yaw']
                    np.testing.assert_allclose(d[xyz], base[xyz], atol=1e-8, rtol=0)
                cols = ['gt_x', 'gt_y', 'gt_yaw']
                d[cols] = base[cols]
                d['z_error_m'] = d.z
                errors(d)
                a, b = scales if arm in ('tuned', 'weighted') else (1., 1.)
                if weight not in ('all', 'full'):
                    a, b = np.array(weight.split('_'), float)/100
                for route in ('mapping', *SIDES, 'queries'):
                    g = d[d.route.isin(SIDES) if route == 'queries' else d.route == route]
                    v = g[g.valid == 1]
                    good = v[~v.bad]
                    first = good.loc[(good.t.shift(-2)-good.t) == 600_000_000, 't']
                    rows.append(dict(batch=root.name, phase=phase, arm=arm, route=route,
                                     stage='full' if weight == 'full' else 'fixed', support=a, direction=b,
                                     missing=len(g)-len(v), bad=v.bad.sum(),
                                     first_s=first.min()*1e-9 if route in SIDES else None,
                                     coarse=g.coarse_pair.sum(), loops=(g.kind == 'loop').sum(),
                                     weak=(g.support_add > 0).sum(), long=(g.direction_add > 0).sum(),
                                     **stats(v), loss_m=rms(np.hypot(v.xy, .05*v.deg))))
    return pd.DataFrame(rows)


def summarize(data):
    group = ['batch', 'arm', 'stage', 'support', 'direction']
    q = data[data.route == 'queries'].groupby(group)
    result = q.agg(missing=('missing', 'sum'), bad=('bad', 'sum'), windows=('n', 'sum'),
                   xy_m=('xy_rmse_m', 'mean'), yaw_deg=('yaw_rmse_deg', 'mean'),
                   peak_lat_m=('lat_peak_m', 'max'), peak_yaw_deg=('yaw_peak_deg', 'max'),
                   loss_m=('loss_m', 'mean'))
    m = data[data.route == 'mapping'].groupby(group)
    result['map_xy_m'] = m.xy_rmse_m.mean()
    result['map_bad'] = m.bad.sum()
    for k in ('coarse', 'weak', 'long'):
        result['map_'+k] = m[k].sum()
        result['query_'+k] = q[k].sum()
    return result.reset_index()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, nargs='?', default=Path('build/tuning'))
    parser.add_argument('--out', type=Path, default=Path('docs/ablation13/tuning'))
    parser.add_argument('--jobs', type=int, default=5)
    parser.add_argument('--score-only', action='store_true')
    args = parser.parse_args()
    train, valid = args.root/'train', args.root/'valid'
    if not args.score_only:
        run(train, PHASES, GRIDS, args.jobs, ())
    grid = summarize(evaluate(train, GRIDS, ()))
    choice = grid[(grid.stage == 'fixed') & (grid.arm == 'split')].sort_values(['bad', 'missing', 'loss_m']).iloc[0]
    scales = choice.support, choice.direction
    print('Frozen training scales', *scales, flush=True)
    extra = ('tuned', 'no_coarse', 'sparse_split', 'sparse_off', 'reference', 'guarded', 'strict', 'sparse_strict')
    test = args.root/'test'
    confirm = ('reference', 'strict', 'sparse_strict', 'sparse_off')
    if not args.score_only:
        run(valid, PHASES, GRIDS, args.jobs, ())
        for batch in (train, valid):
            run(batch, PHASES, extra, args.jobs, scales)
        run(test, PHASES, confirm, args.jobs, ())
    data = pd.concat([evaluate(train, GRIDS+extra, scales), evaluate(valid, GRIDS+extra, scales),
                      evaluate(test, confirm, ())])
    args.out.mkdir(exist_ok=True, parents=True)
    evidence = []
    for batch in (train, valid, test):
        for phase in PHASES:
            for arm in ('reference', 'strict'):
                d = pd.read_csv(batch/str(phase)/arm/'poses.csv')
                loops = d[(d.weight == 'full') & (d.route == 'mapping') & (d.kind == 'loop')]
                evidence.append(loops.assign(batch=batch.name, phase=phase, arm=arm))
    cols = ['batch', 'phase', 'arm', 't', 'i', 'j', 'baseline', 'rho', 'coarse_pair', 'agreement_m',
            'innovation_m', 'support_add', 'direction_add']
    versions = [Path(name) for name in ('tests/ablation.cpp', 'tests/tune_capture.sh', 'tests/tune_loops.py',
                                        'tests/score_ablation.py', 'tests/field_ros.py', 'tests/field_scans.py',
                                        'config/indoor.yaml', 'build/lixvo_ablation', 'src/slam.cpp', 'src/node.cpp',
                                        'include/lixvo/slam.hpp', 'launch/indoor.launch.py', 'tools/drive/drive.py')]
    for batch in (train, valid, test):
        for pattern in ('*.scans', '*_truth.csv', '*_raw.npz'):
            versions.extend((batch/'graph').glob(pattern))
    with (args.out/'manifest.sha256').open('w') as stream:
        for path in sorted(versions):
            stream.write(f'{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}\n')
    mapping = pd.concat(evidence)[cols]
    assert not mapping.duplicated(['batch', 'phase', 'arm', 't', 'i', 'j']).any()
    save(args.out, 'mapping', mapping)
    save(args.out, 'summary', summarize(data))
    save(args.out, 'routes', data[data.stage == 'full'])
    save(args.out, 'weights', data[(data.stage == 'fixed') & data.route.isin(['mapping', 'queries'])])
