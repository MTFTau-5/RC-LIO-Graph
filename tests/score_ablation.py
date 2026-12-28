"""Section 13.2. Score the frozen backend, fixed graphs and paired ROS runs."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial.distance import cdist
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import maximum_bipartite_matching

SIDES = ('north', 'south', 'east', 'west')
ARMS = ('all', 'no_roi', 'no_fill', 'no_coarse', 'coarse_query_off', 'no_recount', 'no_reg', 'loop00', 'loop01', 'loop10',
        'cap_roi', 'cap_no_roi', 'sparse_on', 'sparse_off', 'sparse_query_off')
LOOPS = ('all', 'loop00', 'loop01', 'loop10')
HOP = 300_000_000


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def rms(x):
    return np.sqrt(np.mean(np.asarray(x)**2)) if len(x) else np.nan


def errors(d):
    dx, dy = d.x-d.gt_x, d.y-d.gt_y
    d['xy'] = np.hypot(dx, dy)
    d['lat'] = abs(dy*np.cos(d.gt_yaw)-dx*np.sin(d.gt_yaw))
    d['deg'] = abs(np.degrees(wrap(d.yaw-d.gt_yaw)))
    d['bad'] = (d.valid == 1) & ((d.xy > .25) | (d.deg > 5))
    return d


def relative(d, steps, duration, tolerance=0):
    """SE(2) increments in the starting body frame, no trajectory alignment."""
    a, b = d.iloc[:-steps].reset_index(drop=True), d.iloc[steps:].reset_index(drop=True)
    ok = (abs(b.t-a.t-duration) <= tolerance) & (a.route == b.route)

    def motion(prefix):
        x, y, yaw = (prefix+k for k in ('x', 'y', 'yaw'))
        return ((b[x]-a[x])+1j*(b[y]-a[y]))*np.exp(-1j*a[yaw]), b[yaw]-a[yaw]

    p, r = motion('')
    q, s = motion('gt_')
    return dict(pairs=ok.sum(), rpe_m=rms(abs(p-q)[ok]), rpe_deg=rms(np.degrees(wrap(r-s))[ok]))


def stats(d):
    return dict(n=len(d), xy_rmse_m=rms(d.xy), xy_p95_m=d.xy.quantile(.95), z_rmse_m=rms(d.z_error_m),
                yaw_rmse_deg=rms(d.deg), lat_peak_m=d.lat.max(), yaw_peak_deg=d.deg.max())


def summarize(d, control):
    v = d[d.valid == 1]
    ok = v[~v.bad]
    first = ok.loc[ok.t.shift(-2)-ok.t == 2*HOP, 't'] if d.route.nunique() == 1 else []
    common = v[control.valid.loc[v.index] == 1]
    return dict(windows=len(d), missing=len(d)-len(v), bad=len(v[v.bad]), good=len(ok),
                first_out_s=v.t.iloc[0]*1e-9 if len(v) and d.route.nunique() == 1 else None,
                first_good3_s=first.iloc[0]*1e-9 if len(first) else None,
                false_initial=v.bad.iloc[0] if len(v) and d.route.nunique() == 1 else None,
                **stats(v), good_xy_m=rms(ok.xy), good_yaw_deg=rms(ok.deg),
                bad_xy_m=rms(v[v.bad].xy), bad_yaw_deg=rms(v[v.bad].deg),
                shared=len(common), shared_xy_m=rms(common.xy), control_xy_m=rms(control.loc[common.index].xy),
                shared_yaw_deg=rms(common.deg), control_yaw_deg=rms(control.loc[common.index].deg))


def truth_series(root):
    gt = {k: np.loadtxt(root/'graph'/f'{k}_truth.csv', delimiter=',') for k in ('mapping', *SIDES)}
    origin = gt['mapping'][0].copy()
    assert origin[2] == 0  # Fixed survey origin of this recording.
    for k, v in gt.items():
        assert len(v) == 200*(97 if k == 'mapping' else 46)
        v[:, :2] -= origin[:2]
        v[:, 2] = np.unwrap(v[:, 2])

    def sample(k, t):
        return np.stack([np.interp(t*2e-7, np.arange(len(gt[k])), c) for c in gt[k].T], axis=-1)
    return sample


def save(out, name, rows):
    pd.DataFrame(rows).to_csv(out/(name+'.csv'), index=False, float_format='%.10g')


def backend(root, out, sample):
    tables, events, local, coarse = [], [], [], []
    controls = {}
    for arm in ARMS:
        poses = pd.read_csv(root/arm/'poses.csv')
        features = pd.read_csv(root/arm/'features.csv')
        for weight, frame in poses.groupby('weight', sort=False):
            stage, name = ('full', arm) if weight == 'full' else ('fixed', weight)
            d = frame.reset_index(drop=True)
            shared_map = arm.endswith('_query_off')
            if shared_map:
                d.index = reference.index[reference.route != 'mapping']
            if stage == 'full' and arm == 'all':
                for route, g in d.groupby('route'):
                    d.loc[g.index, ['gt_x', 'gt_y', 'gt_yaw']] = sample(route, g.t.to_numpy())
                reference = d.copy()
            else:
                assert d[['route', 't']].equals(reference.loc[d.index, ['route', 't']])
                for k in ('gt_x', 'gt_y', 'gt_yaw'):
                    d[k] = reference[k]
            assert d[['route', 't']].equals(features.set_axis(d.index)[['route', 't']])
            if stage == 'fixed':
                cols = ['i', 'j', 'kind', 'key', 'valid', 'zx', 'zy', 'zyaw', 'coarse_pair']
                assert d[cols].equals(reference[cols])
                if name == 'all':
                    cols = ['x', 'y', 'z', 'yaw', 'support_add', 'direction_add']
                    np.testing.assert_allclose(d[cols], reference[cols], atol=1e-8, rtol=0)
            d['z_error_m'] = d.z
            errors(d)
            if stage == 'full' and arm in ('all', 'cap_roi', 'sparse_on'):
                controls[arm] = d
            control_name = 'cap_roi' if name.startswith('cap_') else 'sparse_on' if name.startswith('sparse_') else 'all'
            control = controls[control_name]
            for route in ('mapping', *SIDES, 'queries'):
                if shared_map and route == 'mapping':
                    continue
                g = d[d.route.isin(SIDES) if route == 'queries' else d.route == route]
                meta = dict(stage=stage, arm=name, route=route)
                tables.append(dict(**meta, control=control_name, **summarize(g, control)))
                if route == 'queries':
                    continue
                if route == 'mapping' and name in ('all', 'no_reg'):
                    e = g[g.kind == 'local']
                    local.append(dict(**meta, **relative(g, 3, 3*HOP), edges=len(e),
                                      median_mm=e.pull_xy.median()*1000, p95_mm=e.pull_xy.quantile(.95)*1000,
                                      max_mm=e.pull_xy.max()*1000, p95_deg=abs(np.degrees(e.pull_yaw)).quantile(.95)))
                if stage == 'full' and name in ('all', 'no_coarse', 'coarse_query_off', 'sparse_on', 'sparse_off', 'sparse_query_off'):
                    f = features.set_axis(d.index).loc[g.index]
                    coarse.append(dict(**meta, **f[['attempts', 'seeds', 'proposed', 'confirmed']].sum().to_dict(),
                                       **{k: tables[-1][k] for k in ('first_out_s', 'first_good3_s', 'false_initial', 'bad', 'missing')}))
                if name not in LOOPS:
                    continue
                keys = d[(d.key == 1) & d.route.isin(['mapping', route])]
                for edge in g[g.kind == 'loop'].itertuples():
                    target = keys.iloc[edge.i]
                    assert target.j == edge.i and keys.iloc[edge.j].t == edge.t
                    dx = edge.gt_x-target.gt_x
                    dy = edge.gt_y-target.gt_y
                    z = (dx+1j*dy)*np.exp(-1j*target.gt_yaw)
                    row = dict(**meta, t=edge.t, i=edge.i, j=edge.j, coarse_pair=edge.coarse_pair,
                               edge_xy_error_m=abs(z-(edge.zx+1j*edge.zy)),
                               edge_yaw_error_deg=abs(np.degrees(wrap(edge.gt_yaw-target.gt_yaw-edge.zyaw))),
                               baseline_m=edge.baseline, rho=edge.rho,
                               support_add=edge.support_add, direction_add=edge.direction_add)
                    for label, start in [('before', -4), ('after', 0)]:
                        span = g[(g.valid == 1) & (g.t >= edge.t+start*HOP) & (g.t < edge.t+(start+4)*HOP)]
                        row[label+'_n'] = len(span)
                        row[label+'_lat_m'] = span.lat.max()
                        row[label+'_yaw_deg'] = span.deg.max()
                    events.append(row)
    for name, rows in [('scores', tables), ('loop_events', events), ('local_edges', local), ('coarse', coarse)]:
        save(out, name, rows)
    details = []
    for arm in ('all', 'no_recount'):
        evidence = pd.read_csv(root/arm/'candidates.csv')
        evidence.insert(0, 'arm', arm)
        details.append(evidence)
    save(out, 'inliers', pd.concat(details))
    high = []
    for evidence in details:
        g = evidence[evidence.overlap >= .68]
        weak = g[g.distributed == 0]
        high.append(dict(arm=evidence.arm.iloc[0], reciprocal=len(evidence), high=len(g),
                         **g[['seed_f', 'seed_r', 'post_f', 'post_r']].mean().to_dict(),
                         weak=len(weak), below_four=(weak[['post_f', 'post_r']].min(axis=1) < 4).sum(),
                         high_accepted=g.accepted.sum(), weak_high_accepted=weak.accepted.sum(),
                         accepted=evidence.accepted.sum(), weak_accepted=evidence[evidence.distributed == 0].accepted.sum()))
    save(out, 'support', high)


def matches(query, target):
    """Maximum number of one-to-one 3D matches, strong query corners first."""
    if query is None or target is None:
        return 0, 0
    q, qb, strong = query
    m, mb, _ = target
    neighbors = cdist(q, m) < .18
    for i, j in zip(*np.nonzero(neighbors)):
        a, b = int(qb[i]), int(mb[j])
        neighbors[i, j] = 2*(a & b).bit_count() >= .6*(a.bit_count()+b.bit_count())

    def count(matrix):
        return (maximum_bipartite_matching(csr_matrix(matrix), perm_type='column') >= 0).sum()
    n = count(neighbors[:strong]) if strong else 0
    return n, count(neighbors)-n


def feature_scores(root, out, sample):
    rows = []
    arms = ('all', 'no_roi', 'no_fill', 'cap_roi', 'cap_no_roi')
    tables = {arm: pd.read_csv(root/arm/'features.csv') for arm in arms}
    # Pair the same query and survey windows in every arm, independently of retrieval.
    common = set.intersection(*(set(f.loc[(f.route == 'mapping') & (f.key == 1), 't']) for f in tables.values()))
    times = np.array(sorted(common))
    survey = sample('mapping', times)
    for arm, table in tables.items():
        corners = pd.read_csv(root/arm/'corners.csv')
        points = {}
        for route, data in corners.groupby('route'):
            x, y, a = sample(route, data.t.to_numpy()).T
            p = (data.x+1j*data.y)*np.exp(1j*a)+x+1j*y
            data = data.assign(x=np.real(p), y=np.imag(p))
            for t, g in data.groupby('t'):
                points[route, t] = (g[['x', 'y', 'z']].to_numpy(), g.bits.to_numpy(), int((g.added == 0).sum()))
        m = table[table.route == 'mapping']
        rows.append(dict(arm=arm, route='mapping', windows=len(m), strong=m.strong.sum(), added=m.added.sum()))
        for route in SIDES:
            q = table[table.route == route]
            gt = sample(route, q.t.to_numpy())
            ranks = q[[f'rank{i}' for i in range(1, 6)]].to_numpy()
            dist = np.linalg.norm(sample('mapping', ranks)[:, :, :2]-gt[:, None, :2], axis=2)
            hits = ((ranks >= 0) & (dist <= 1.5)).any(axis=1)
            near = cdist(gt[:, :2], survey[:, :2])
            near[abs(wrap(gt[:, None, 2]-survey[:, 2])) > np.pi/4] = np.inf
            strong = added = repeated = extra = paired = 0
            for i, row in enumerate(q.itertuples()):
                j = near[i].argmin()
                if near[i, j] > 1.5:
                    continue
                paired += 1
                strong += row.strong
                added += row.added
                a, b = matches(points.get((route, row.t)), points.get(('mapping', times[j])))
                repeated += a
                extra += b
            rows.append(dict(arm=arm, route=route, windows=len(q), strong=q.strong.sum(), added=q.added.sum(),
                             top5=hits.sum(), empty=(ranks[:, 0] < 0).sum(), paired=paired, paired_strong=strong,
                             paired_added=added, strong_matches=repeated, extra_matches=extra))
    df = pd.DataFrame(rows)
    total = df[df.route != 'mapping'].groupby('arm', as_index=False).sum(numeric_only=True).assign(route='queries')
    df = pd.concat([df, total])
    df['top5_rate'] = df.top5/df.windows
    df['matches_per_pair'] = (df.strong_matches+df.extra_matches)/df.paired
    save(out, 'features', df)


def ros_stream(root, mode, route, kind):
    d = pd.read_csv(root/mode/f'{route}_{kind}.csv').rename(columns={'# seconds': 'seconds'})
    d['t'] = (d.seconds*1e9).round().astype('int64')
    assert (np.diff(d.t) > 0).all()
    d['route'] = route
    d['valid'] = 1
    return errors(d)


def ros_scores(root, out):
    series, recovery, inputs = {}, [], {}
    for mode, name in [('graph', 'local_opt'), ('shadow', 'eskf')]:
        series[name] = pd.concat([ros_stream(root, mode, route, 'global') for route in SIDES], ignore_index=True)
        for gap in json.loads((root/'recovery'/f'{mode}.json').read_text())['gaps']:
            recovery.append(dict(source=name, **{k: gap[k] for k in ('sensor', 'seconds', 'global_recovery_ms', 'jump_m')}))
    for route in SIDES:
        opt = ros_stream(root, 'graph', route, 'local_opt')
        local = ros_stream(root, 'graph', route, 'local')
        j = np.searchsorted(local.t, opt.t)
        assert j.min() > 0 and j.max() < len(local)
        assert (local.t.to_numpy()[j]-local.t.to_numpy()[j-1]).max() <= 15_000_000
        eskf = opt.copy()
        for col in ('x', 'y', 'yaw'):
            values = local[col] if col != 'yaw' else np.unwrap(local[col])
            eskf[col] = np.interp(opt.t, local.t, values)
        for name, d in [('local_opt', opt), ('eskf', eskf)]:
            inputs.setdefault(name, []).append(d)
    keys = ['route', 't']
    common = series['eskf'][keys].merge(series['local_opt'][keys], validate='one_to_one')
    rows = []
    for name, data in series.items():
        paired = data.merge(common, on=keys, validate='one_to_one')
        local = pd.concat(inputs[name], ignore_index=True)
        for route in (*SIDES, 'queries'):
            def subset(frame):
                return frame if route == 'queries' else frame[frame.route == route]
            v, shared = subset(data), subset(paired)
            total = 9200*(4 if route == 'queries' else 1)
            assert (v.t % 5_000_000 == 0).all() and (v.t < 46_000_000_000).all()
            rows.append(dict(source=name, route=route, missing_s=(total-len(v))/200, bad=v.bad.sum(),
                             first_s=v.seconds.min() if route != 'queries' else None, **stats(v),
                             **{'shared_'+k: val for k, val in stats(shared).items()},
                             **relative(shared, 180, 900_000_000),
                             **{'local_'+k: val for k, val in relative(subset(local), 10, 10**9, 50_000_000).items()}))
    save(out, 'sources', rows)
    save(out, 'recovery', recovery)


def manifest(root, out):
    files = [Path('build/lixvo_ablation'), Path('CMakeLists.txt'), Path('config/indoor.yaml'),
             Path('config/mid360_indoor.yaml'), *Path('src').glob('*.cpp'), *Path('include/lixvo').glob('*.hpp'),
             *Path('tests').glob('ablation.*'), Path('tests/ablation_ros.sh'), Path('tests/score_ablation.py'), Path('tests/plot_ablation.py'),
             Path('tests/field_ros.py'), Path('tests/recovery_ros.py')]
    for pattern in ('graph/*.scans', 'graph/*_raw.npz', 'graph/*_truth.csv', 'graph/ros_reference.map',
                    'graph/*_global.csv', 'graph/*_local*.csv', 'shadow/*_global.csv', 'recovery/*.json'):
        files.extend(root.glob(pattern))
    files.extend(root/arm/'reference.map' for arm in ARMS if not arm.endswith('_query_off'))
    with (out/'manifest.sha256').open('w') as log:
        # The node is relinked when rebuilding with test instrumentation.
        # Preserve the actual capture hashes separately from the current tree.
        (out/'ros_capture.sha256').write_text((root/'ros.sha256').read_text())
        for path in sorted(files):
            log.write(f'{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, nargs='?', default=Path('build/ablation'))
    parser.add_argument('--out', type=Path, default=Path('docs/ablation13'))
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    sample = truth_series(args.root)
    backend(args.root, args.out, sample)
    feature_scores(args.root, args.out, sample)
    ros_scores(args.root, args.out)
    manifest(args.root, args.out)
