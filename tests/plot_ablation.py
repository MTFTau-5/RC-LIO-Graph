"""Draw the mapping event and independent query results from section 13.2."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def main(root, out):
    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.edgecolor': '#c2cdd5', 'text.color': '#192f43',
                         'xtick.color': '#425b70', 'ytick.color': '#425b70', 'axes.axisbelow': True})
    fig, (ax, bars) = plt.subplots(1, 2, figsize=(11, 3.55), layout='constrained', width_ratios=[1.55, 1])
    a, b = '#bb5122', '#147570'
    mapping = np.loadtxt(root/'graph/mapping_truth.csv', delimiter=',')
    events = read(out/'loop_events.csv')
    for arm, color, label in [('all', a, '全开'), ('no_coarse', b, '关闭粗配准并重建地图')]:
        p = [r for r in read(root/arm/'poses.csv') if r['route'] == 'mapping' and r['weight'] == 'full']
        t, x, y = np.array([[float(r[k]) for k in ('t', 'x', 'y')] for r in p]).T
        t *= 1e-9
        u, v = [np.interp(t*200, np.arange(len(z)), z-z[0]) for z in mapping.T[:2]]
        # Break lines at windows skipped by the frontend health filter.
        err = 100*np.hypot(x-u, y-v)
        idx = np.flatnonzero(np.diff(t) > .31)+1
        ax.plot(np.insert(t, idx, np.nan), np.insert(err, idx, np.nan), color=color, lw=1.8, label=label)
        rows = read(out/'scores.csv')
        values = [next(float(r['xy_rmse_m'])*100 for r in rows if r['stage'] == 'full' and r['arm'] == arm
                       and r['route'] == k) for k in ('north', 'south', 'east', 'west')]
        rect = bars.bar(np.arange(4)+(-.18 if arm == 'all' else .18), values, width=.34, color=color)
        bars.bar_label(rect, fmt='%.2f', padding=3, size=9)
    for e in events:
        if e['stage'] == 'full' and e['arm'] == 'all' and e['coarse_pair'] == '1' and e['route'] == 'mapping':
            t = int(e['t'])*1e-9
            ax.axvline(t, color='#344455', ls='--', lw=1)
            ax.text(t-.6, .92, f'{t:.3f} s  回环确认', transform=ax.get_xaxis_transform(),
                    ha='right', fontproperties=font)
    ax.set(xlim=(56, 97), ylim=(0, 20))
    ax.set_xlabel('建图时间（秒）', fontproperties=font)
    ax.legend(prop=font, frameon=False, loc='upper left')
    bars.set_xticks(range(4), ['北', '南', '东', '西'], fontproperties=font)
    bars.set_ylim(0, 12)
    for panel, title in [(ax, '建图时的平面误差（厘米）'), (bars, '四次独立查询的平面 RMSE（厘米）')]:
        panel.grid(axis='y', color='#e5ecef')
        panel.set_title(title, loc='left', fontproperties=font, fontsize=14, pad=14)
    fig.savefig(out/'coarse.png', dpi=160)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, nargs='?', default=Path('build/ablation'))
    parser.add_argument('--out', type=Path, default=Path('docs/ablation13'))
    args = parser.parse_args()
    main(args.root, args.out)
