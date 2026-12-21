#!/usr/bin/env python3
"""Generate report figures from the locked evaluation result JSONs/CSVs.

Reads only the aggregate results under the directories passed as arguments
(`docs/assets/vision/` after copying from Local/) and writes PNG figures
next to them. Safe to re-run; deterministic and no dataset/weights needed.
"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

plt.rcParams.update({
    'figure.dpi': 140,
    'savefig.bbox': 'tight',
    'font.size': 9,
})

VERDICT_COLORS = {
    'PASS': '#2e8b57',
    'DEFECTIVE': '#c62828',
    'REVIEW': '#e08a1e',
}


def load_rows(path):
    with open(path, newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def plot_threshold_sweeps(bare_dir, solder_dir, out):
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), sharey=True)
    for ax, name, path in (
        (axes[0], 'Bare board', bare_dir),
        (axes[1], 'Solder', solder_dir),
    ):
        rows = load_rows(path / 'threshold_sweep.csv')
        tau = [float(r['threshold']) for r in rows]
        recall = [float(r['recall']) for r in rows]
        fnr = [float(r['false_negative_rate']) for r in rows]
        precision = [float(r['precision']) for r in rows]
        ax.plot(tau, recall, label='recall', color='#2e8b57', lw=2)
        ax.plot(tau, precision, label='precision', color='#1f5fbf', lw=2)
        ax.plot(tau, fnr, label='false negative rate', color='#c62828',
                lw=1.8, ls='--')
        ax.set_title(name)
        ax.set_xlabel('global confidence threshold')
        ax.set_ylim(-0.03, 1.05)
        ax.grid(alpha=0.3)
        ax.axvline(0.6, color='#555555', ls=':', lw=1)
    axes[0].set_ylabel('image-level score')
    axes[0].legend(loc='lower left', fontsize=8)
    fig.suptitle('Held-out test split: image-level metrics vs threshold '
                 '(dotted = decision min_confidence 0.6)', y=1.03)
    fig.savefig(out)
    plt.close(fig)


def plot_per_class(bare_dir, solder_dir, out):
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.2))
    for col, (name, path) in enumerate((
        ('Bare board YOLO26s', bare_dir),
        ('Solder YOLO26m', solder_dir),
    )):
        rows = load_rows(path / 'per_class.csv')
        labels = [r['class'].replace('_', '\n') for r in rows]
        x = np.arange(len(rows))
        ax = axes[0, col]
        ax.bar(x - 0.2, [float(r['box_precision']) for r in rows],
               width=0.4, label='precision', color='#1f5fbf')
        ax.bar(x + 0.2, [float(r['box_recall']) for r in rows],
               width=0.4, label='recall', color='#2e8b57')
        ax.set_ylim(0, 1.05)
        ax.set_xticks(x, labels, fontsize=6.5)
        ax.set_title(f'{name}: box P/R at operating thresholds')
        ax.grid(axis='y', alpha=0.3)
        if col == 0:
            ax.legend(fontsize=8, loc='lower right')

        ax = axes[1, col]
        ax.bar(x, [float(r['ap50_95']) for r in rows],
               color='#7b4fa0')
        ax.set_ylim(0, 1.05)
        ax.set_xticks(x, labels, fontsize=6.5)
        ax.set_title(f'{name}: per-class AP@50-95')
        ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def plot_routing(cell, out):
    backends = list(cell['synthetic'].keys())
    categories = ['clean', 'defective', 'uncertain']
    fig, axes = plt.subplots(1, len(categories), figsize=(12, 3.4),
                             sharey=False)
    for ax, category in zip(axes, categories):
        x = np.arange(len(backends))
        bottom = np.zeros(len(backends))
        for route, color in (('accept', '#2e8b57'), ('review', '#e08a1e'),
                             ('reject', '#c62828')):
            values = np.array([
                cell['synthetic'][b]['categories'][category]['routes'][route]
                / max(1, cell['synthetic'][b]['categories'][category]['total'])
                for b in backends])
            ax.bar(x, values, bottom=bottom, label=route, color=color)
            bottom += values
        ax.set_xticks(x, [b.replace('_', '\n') for b in backends], fontsize=7)
        ax.set_ylim(0, 1.02)
        ax.set_title(f'synthetic truth: {category}')
        ax.grid(axis='y', alpha=0.25)
    axes[0].set_ylabel('fraction of boards')
    axes[-1].legend(fontsize=8, loc='lower right')
    fig.suptitle('Cross-domain synthetic feeder set: decision routing '
                 'by backend', y=1.03)
    fig.savefig(out)
    plt.close(fig)


def plot_synthetic_raw(cell, out):
    backends = list(cell['synthetic'].keys())
    categories = ['clean', 'defective', 'uncertain']
    fig, axes = plt.subplots(1, len(categories), figsize=(12, 3.4),
                             sharey=True)
    for ax, category in zip(axes, categories):
        x = np.arange(len(backends))
        bottom = np.zeros(len(backends))
        for verdict, color in VERDICT_COLORS.items():
            values = np.array([
                cell['synthetic'][b]['categories'][category]['raw'][verdict]
                / max(1, cell['synthetic'][b]['categories'][category]['total'])
                for b in backends])
            ax.bar(x, values, bottom=bottom, label=verdict, color=color)
            bottom += values
        ax.set_xticks(x, [b.replace('_', '\n') for b in backends], fontsize=7)
        ax.set_ylim(0, 1.02)
        ax.set_title(f'synthetic truth: {category}')
        ax.grid(axis='y', alpha=0.25)
    axes[0].set_ylabel('fraction of boards')
    axes[-1].legend(fontsize=8, loc='lower right')
    fig.suptitle('Cross-domain synthetic feeder set: raw inspection verdict '
                 'by backend', y=1.03)
    fig.savefig(out)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bare-dir', type=Path, required=True)
    parser.add_argument('--solder-dir', type=Path, required=True)
    parser.add_argument('--cell-json', type=Path, required=True)
    parser.add_argument('--out-dir', type=Path, required=True)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    with open(args.cell_json, encoding='utf-8') as handle:
        cell = json.load(handle)
    plot_threshold_sweeps(
        args.bare_dir, args.solder_dir,
        args.out_dir / 'threshold_sweeps.png')
    plot_per_class(
        args.bare_dir, args.solder_dir,
        args.out_dir / 'per_class_metrics.png')
    plot_routing(cell, args.out_dir / 'cross_domain_routing.png')
    plot_synthetic_raw(cell, args.out_dir / 'cross_domain_raw_verdicts.png')
    print(f'figures written under {args.out_dir}')


if __name__ == '__main__':
    main()
