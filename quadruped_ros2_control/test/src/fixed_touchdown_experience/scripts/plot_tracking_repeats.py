#!/usr/bin/env python3
"""Plot the four tracking distributions from independent obstacle runs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import LogLocator, MaxNLocator, StrMethodFormatter
import numpy as np

from plot_figures import BLUE, ORANGE, GREEN, require_matplotlib_panel_alignment

MODES = ('off', 'hocbf', 'full')
LABELS = ('Nominal', 'HOCBF', 'HOCBF+Tube')
COLORS = (BLUE, ORANGE, GREEN)
PANELS = (
    ('peak_error_m', 1000, 'Peak position error', 'Peak error (mm)'),
    ('rms_error_m', 1000, 'Position error RMS', 'RMS error (mm)'),
    ('above20_fraction', 100, 'Position error >20 mm', 'Sample fraction (%)'),
    ('core_tube_violation_fraction', 100, 'Joint tube violations', 'Core samples (%)'),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with (args.data/'analysis/trials.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    protocol = json.loads((args.data/'protocol.json').read_text())
    modes = protocol['modes']
    plt.rcParams.update({'font.family': 'sans-serif', 'pdf.fonttype': 42, 'svg.fonttype': 'none',
                         'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, axes = plt.subplots(2, 2, figsize=(180 / 25.4, 125 / 25.4))
    fig.subplots_adjust(left=.13, right=.98, top=.88, bottom=.16, hspace=.64, wspace=.34)
    for index, (ax, (key, scale, title, ylabel)) in enumerate(zip(axes.flat, PANELS)):
        labels, plotted = [], []
        for position, mode in enumerate(modes):
            mode_index = MODES.index(mode)
            color = COLORS[mode_index]
            values = [float(row[key])*scale for row in rows
                      if row['mode'] == mode and row[key] not in ('', 'None')]
            values = [value for value in values if np.isfinite(value)]
            labels.append(f'{LABELS[mode_index]}\n(n={len(values)})')
            if values:
                plotted.extend(values)
                ax.boxplot([values], positions=[position], widths=.46, whis=(0, 100),
                           showfliers=False, patch_artist=True,
                           boxprops=dict(facecolor=color, edgecolor=color, alpha=.26),
                           medianprops=dict(color=color, linewidth=1.8))
        if plotted and index < 3 and min(plotted) > 0:
            ax.set_yscale('log')
            ax.yaxis.set_major_locator(LogLocator(base=10, subs=(1, 2, 5), numticks=15))
            ax.yaxis.set_major_formatter(StrMethodFormatter('{x:g}'))
            ylabel = ylabel[:-1] + ', log scale)'
        elif index == 3:
            if plotted:
                ax.set_ylim(max(0, min(plotted)-5), min(100, max(plotted)+5))
            else:
                ax.set_ylim(0, 100)
            ax.yaxis.set_major_locator(MaxNLocator(nbins=5, steps=[1, 2, 5, 10]))
        else:
            ax.set_ylim(bottom=0)
        ax.minorticks_off()
        ax.set_xticks(range(len(modes)), labels)
        ax.set_xlim(-.55, len(modes)-.45)
        ax.set_title(title, fontsize=10, pad=10)
        ax.set_ylabel(ylabel)
        ax.text(0, 1.08, chr(97+index), transform=ax.transAxes, fontweight='bold', fontsize=11)
        ax.grid(axis='x', visible=False)
        ax.grid(axis='y', alpha=.24, linewidth=.6)
    fig.suptitle(f"{protocol['height_m']*100:g} cm obstacle, {protocol['speed_mps']:g} m/s",
                 fontsize=11, y=.985)
    fig.text(.13, .035, 'Whiskers show observed minima and maxima. Failed runs with valid samples are included.',
             fontsize=8)
    args.output.mkdir(parents=True, exist_ok=True)
    output = args.output/'tracking_repeatability_combined'
    fig.canvas.draw()
    require_matplotlib_panel_alignment(fig, json_out=output.with_suffix('.alignment.json'), strict=True)
    for suffix in ('.pdf', '.svg', '.png'):
        fig.savefig(output.with_suffix(suffix), dpi=600)
    plt.close(fig)


if __name__ == '__main__':
    main()
