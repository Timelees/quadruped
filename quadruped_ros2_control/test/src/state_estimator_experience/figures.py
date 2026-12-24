"""Render the matched comparisons from metrics.py, with no trajectory fitting."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np

from metrics import METHODS, FIELDS, UNITS
from paired_run import DURATION

plt.rcParams.update({'font.family': 'Liberation Sans', 'font.size': 7, 'axes.labelsize': 7,
                     'xtick.labelsize': 6.5, 'ytick.labelsize': 6.5, 'legend.fontsize': 7,
                     'axes.linewidth': .55, 'xtick.major.width': .5, 'ytick.major.width': .5,
                     'xtick.major.size': 2.5, 'ytick.major.size': 2.5,
                     'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'none',
                     'savefig.dpi': 600, 'axes.axisbelow': True})
COLORS = ['#2859AB', '#B64D92', '#008470', '#975719', '#7051A1', '#1489B0', '#628022', '#D63F20']
MARKS = ['^', 's', 'D', 'v', 'o', 'P', 'X', '*']
LINES = ['-', '--', '-.', ':', (0, (5, 2)), (0, (3, 1, 1, 1)), (0, (1, 1)), '-']
NAMES = ['Straight', 'Left turn', 'Right turn', 'Circle', 'Curve', 'Slippery patches',
         'Low friction', 'Payload', 'IMU noise', 'Push']


def export(fig, out, name):
    fig.canvas.draw()
    # The skill is only required for publication preflight.
    if '--audit' in sys.argv:
        from audit_panel_alignment import require_matplotlib_panel_alignment
        qa = root/'results'/'qa'
        qa.mkdir(exist_ok=True)
        require_matplotlib_panel_alignment(fig, json_out=qa/f'{name}.json',
            overlay_svg=qa/f'{name}.svg', tolerance_pt=1.5, gutter_tolerance_pt=1.5, strict=True)
    fig.savefig(out/f'{name}.svg')
    fig.savefig(out/f'{name}.png', dpi=600)
    plt.close(fig)


def line(ax, x, y, i, **kw):
    ax.plot(x, y, label=METHODS[i], color=COLORS[i], ls=LINES[i], lw=1 if i == 7 else .78,
            marker=MARKS[i], ms=4.8 if i == 7 else 3.3, mec=COLORS[i], mew=.65,
            mfc=COLORS[i] if i in (0, 7) else 'white', **kw)


def overview(out, rows, diagnostic=False):
    fig, axes = plt.subplots(2, 2, figsize=(180/25.4, 128/25.4))
    fig.subplots_adjust(left=.112, right=.982, top=.874, bottom=.17, hspace=.43, wspace=.33)
    ids = np.arange(1, len(DURATION)+1)
    excluded = {int(r['id']) for r in rows if r['status'] != 'ok'}
    for k, (key, ax) in enumerate(zip(FIELDS, axes.flat)):
        for i, method in enumerate(METHODS):
            values = [float(r[key]) if diagnostic or r['status'] == 'ok' else np.nan
                      for r in rows if r['method'] == method]
            line(ax, ids, values, i)
        for j in excluded:
            ax.axvspan(j-.28, j+.28, color='#EFF1F4', lw=0, zorder=0)
        ax.set(xticks=ids, xlim=(.65, len(ids)+.35), xlabel='Trajectory ID',
               ylabel=f"{key.replace('_', ' ')} ({UNITS[key]})")
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.grid(axis='y', color='#DBDFE4', lw=.4)
        ax.text(-.24, 1.03, 'abcd'[k], weight='bold', fontsize=9, transform=ax.transAxes)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='upper center', ncol=4,
               frameon=False, columnspacing=2.5, handlelength=3.2)
    for j, indices in enumerate((range(5), range(5, len(ids)))):
        fig.text(.53, .076-.034*j, '      '.join(f'{i+1}  {NAMES[i]}' for i in indices),
                 ha='center', size=6.5)
    if excluded:
        note = 'Shaded courses are diagnostic only' if diagnostic else 'Shaded courses excluded from scoring'
        fig.text(.53, .006, note, ha='center', size=6.5, weight='bold')
    export(fig, out, 'metrics_all' if diagnostic else 'metrics')


def trajectory(out, index, route, record):
    status = record['status']
    traces = [np.loadtxt(root/route/f'{name}.csv', delimiter=',', skiprows=1, usecols=(0, 1, 2))
              for name in ['Gazebo', *METHODS]]
    t = traces[0][:, 0]
    for trace in traces[1:]:
        np.testing.assert_array_equal(trace[:, 0], t)
    use = (t >= 0) & (t <= DURATION[route])
    xy = np.stack([trace[use, 1:] for trace in traces], axis=1)
    gt = xy[:, 0] - [float(record['gazebo_origin_x_m']), float(record['gazebo_origin_y_m'])]
    xy[:, 0] = gt
    error = xy[:, 1:] - gt[:, None]
    rms = np.sqrt(np.mean(np.sum(error**2, axis=2), axis=0))*1000
    # Preserve real coordinates for the overview. Apply one common display
    # gain to the full XY difference vector only on metre-scale bends.
    gain = {'left': 10, 'right': 10, 'circle': 10, 'curve': 15}.get(route, 1)
    displayed = gt[:, None] + gain*error
    fig = plt.figure(figsize=(180/25.4, 181/25.4))
    if gain > 1:
        grid = fig.add_gridspec(3, 3, left=.084, right=.975, top=.847, bottom=.09,
                                wspace=.28, hspace=.33)
        axes = [fig.add_subplot(cell) for cell in grid]
    else:
        grid = fig.add_gridspec(5, 2, left=.084, right=.975, top=.847, bottom=.09,
                                height_ratios=[1.55, 1, 1, 1, 1], wspace=.18, hspace=.65)
        axes = [fig.add_subplot(grid[0, :])] + [
            fig.add_subplot(grid[1+i//2, i%2]) for i in range(len(METHODS))]
    main = axes[0]
    for i, method in enumerate(METHODS):
        line(main, *xy[:, i+1].T, i, markevery=(int(len(gt)*(i+.5)/32), len(gt)//4))
    main.plot(*gt.T, lw=1, color='#17202A', label='Gazebo')
    main.set_title('All methods  /  Actual XY', loc='left', fontsize=7.5, weight='bold')
    lo = np.minimum(gt.min(0), displayed.min((0, 1)))
    hi = np.maximum(gt.max(0), displayed.max((0, 1)))
    pad = (hi-lo)*np.array([.055, .10])
    for i, ax in enumerate(axes[1:]):
        pred = displayed[:, i]
        ax.plot(*pred.T, lw=1, color=COLORS[i])
        ax.plot(*gt.T, lw=.85, color='#17202A', ls=(0, (4, 2)))
        ax.set_title(METHODS[i], loc='left', weight='bold', size=7.5, color=COLORS[i])
        ax.set_title(f'{rms[i]:.2f} mm', loc='right', size=7.2)
    # Fit the common XY bounds to the physical panel without clipping a path.
    centre = (hi+lo)/2
    half = (hi-lo)/2 + pad
    if gain > 1:
        box = main.get_position()
        aspect = box.width*fig.get_figwidth()/(box.height*fig.get_figheight())
        half[1] = max(half[1], half[0]/aspect)
        half[0] = half[1]*aspect
    limits = np.stack([centre-half, centre+half]).T
    for ax in axes:
        ax.set(xlim=limits[0], ylim=limits[1])
        ax.grid(color='#DFE4EB', lw=.4)
        ax.xaxis.set_major_locator(MaxNLocator(4 if gain > 1 else 6))
        ax.yaxis.set_major_locator(MaxNLocator(4 if gain > 1 else 3))
    title = f'{index+1:02d}   {NAMES[index]}'
    if status != 'ok':
        title += '   /   Excluded from scores'
    fig.text(.084, .966, title, size=10, weight='bold')
    fig.text(.975, .966, 'Full trajectory   /   XY RMSE in mm', ha='right', size=8)
    handles, labels = main.get_legend_handles_labels()
    fig.legend(handles[-1:]+handles[:-1], labels[-1:]+labels[:-1], ncol=5, loc='upper center',
               bbox_to_anchor=(.52, .951), frameon=False, columnspacing=1.6)
    fig.supylabel('Y (m)', x=.012, fontsize=8)
    fig.supxlabel('X (m)', y=.042, fontsize=8)
    note = (f'Method panels: Gazebo + {gain} × (estimate − Gazebo). RMSE uses original XY coordinates.'
            if gain > 1 else 'All panels use original XY coordinates and common axis limits.')
    fig.text(.53, .012, 'Dashed black = Gazebo.   '+note, ha='center', size=7)
    export(fig, out, f'{index+1:02d}_{route}')


def runtime_figure(out, summary, by_route):
    """Compare pooled latency and the range of scene means on a shared time axis."""
    with summary.open() as f:
        rows = {row['method']: row for row in csv.DictReader(f)}
    with by_route.open() as f:
        scenes = list(csv.DictReader(f))
    names = METHODS + ['shared_contact']
    colors = COLORS + ['#596573']
    labels = METHODS + ['Shared contact']
    fig, (left, right) = plt.subplots(1, 2, figsize=(180/25.4, 97/25.4), sharey=True)
    fig.subplots_adjust(left=.158, right=.974, top=.79, bottom=.18, wspace=.12)
    y = np.arange(len(names))
    mean = np.array([float(rows[name]['mean_us']) for name in names])
    p99 = np.array([float(rows[name]['p99_us']) for name in names])
    left.barh(y, mean, color=colors, height=.52)
    for j, value in enumerate(mean):
        left.text(1.0, j, f'{value:.1f}', transform=left.get_yaxis_transform(), ha='right', va='center', size=6.8)
    left.set_xlim(0, max(float(r['mean_us']) for r in scenes)*1.25)
    left.set_yticks(y, labels)
    left.invert_yaxis()
    for j, name in enumerate(names):
        times = [float(r['mean_us']) for r in scenes if r['method'] == name]
        left.plot(times, j+np.linspace(-.17, .17, len(times)), 'o', ms=2.6,
                  color='white', mec='#25354B', mew=.38)
        right.plot([float(rows[name]['median_us']), p99[j]], [j, j], lw=1.2, color=colors[j])
    for key, symbol, label in [('median_us', 'o', 'Median'), ('p95_us', 's', 'P95'), ('p99_us', 'D', 'P99')]:
        right.scatter([float(rows[name][key]) for name in names], y, marker=symbol, s=14,
                      color='#273449', edgecolor='white', linewidth=.4, label=label, zorder=3)
    right.set_xlim(0, max(p99)*1.08)
    right.legend(ncol=3, frameon=False, loc='lower right', bbox_to_anchor=(1.04, 1.008),
                 columnspacing=.7, handlelength=.9, handletextpad=.35, borderaxespad=0)
    for ax, title in zip((left, right), ('Mean per update', 'Percentiles')):
        ax.set_title(title, loc='left', fontsize=8, weight='bold', pad=6)
        ax.set_xlabel('Elapsed time (µs)')
        ax.grid(axis='x', lw=.4, color='#DBDFE4')
        ax.axhline(len(METHODS)-.5, lw=.6, ls='--', color='#9CA8B8')
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(axis='y', length=0, pad=5)
    fig.text(.04, .932, 'Estimator update time', size=11, weight='bold')
    fig.text(.97, .935, f"{len(DURATION)} routes    /    {int(rows['KF']['frames']):,} updates per method", ha='right')
    fig.text(.04, .038, 'Bars pool all updates. Open circles show individual route means. Shared contact and force estimation is timed separately.')
    export(fig, out, 'runtime')


if __name__ == '__main__':
    root = Path(sys.argv[1]).resolve()
    folder = Path(__file__).resolve().parent/'figure'/root.name
    folder.mkdir(parents=True, exist_ok=True)
    with (root/'results'/'scenarios.csv').open() as f:
        records = list(csv.DictReader(f))
    timing = root/'results'/'runtime_summary.csv'
    if timing.exists():
        runtime_figure(folder, timing, timing.with_name('runtime_scenarios.csv'))
    overview(folder, records)
    if any(r['status'] != 'ok' for r in records):
        overview(folder, records, diagnostic=True)
    for idx, name in enumerate(DURATION):
        trajectory(folder, idx, name, records[idx*len(METHODS)])
