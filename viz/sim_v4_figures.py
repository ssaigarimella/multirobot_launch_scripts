#!/usr/bin/env python3
"""sim_v4_figures.py - the paper's two simulation figures, drawn from the simulation
campaign v4 hand-over (zips of 2026-12-02: results tables and stills).

    python3 -I viz/sim_v4_figures.py <tables_root> <stills_root> <out_dir>

<tables_root> and <stills_root> are the folders the zips were extracted into
(each holds campaign_v4/...). Writes into <out_dir>:

  sim_fault_ablation.png   one drift flight mapped from two poses (shot S3, matched
                           fault input). The two map images are cut from the delivered
                           still (the mesh itself was not delivered); titles, colour
                           bar and the height-error plot are drawn here from
                           csv/pose_errors.csv and csv/figure_interval_metrics.csv.
  sim_replica.png          field replica, two vehicles, mapper floor at -2.4 m, seed 2:
                           the team map at 60, 180 and 360 s from the per-vehicle
                           first-mapped grids (B/metrics/firstmapped_*.npz) and the
                           share of the fenced area mapped against time for both runs
                           (B/metrics/coverage_*.csv).
"""
import csv
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from PIL import Image  # noqa: E402

Image.MAX_IMAGE_PIXELS = None

INK, MUTED, GRID = '#1a1d23', '#5b6470', '#d9dde3'
C_V1, C_V3 = '#1f77b4', '#2ca02c'          # vehicle colours, as in the field figure
C_FUSED, C_RAW = '#0072B2', '#D55E00'

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 8.5, 'axes.edgecolor': MUTED, 'axes.linewidth': 0.6,
    'axes.labelcolor': INK, 'xtick.color': MUTED, 'ytick.color': MUTED, 'text.color': INK,
    'xtick.labelsize': 8, 'ytick.labelsize': 8,
})


def rows(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def clean(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.tick_params(length=2.5, width=0.6)


def fault_ablation(stills, out):
    d = os.path.join(stills, 'campaign_v4', 'shots', 'S3', 'matched-fault-input')
    im = Image.open(os.path.join(d, 'S3_still3_final_white.png')).convert('RGB')
    assert im.size == (1920, 1080), im.size
    maps = [im.crop((90, 210, 879, 721)), im.crop((1040, 210, 1829, 721))]     # the two framed map panels
    m = rows(os.path.join(d, 'csv', 'figure_interval_metrics.csv'))
    map_rms = [float(m[0]['mesh_to_surface_rms_m']), float(m[1]['mesh_to_surface_rms_m'])]
    e = rows(os.path.join(d, 'csv', 'pose_errors.csv'))
    t = np.array([float(r['sim_s']) for r in e])
    fv = np.array([float(r['postfusion_vertical_m']) for r in e])
    rv = np.array([float(r['raw_vertical_m']) for r in e])

    W, Hfig = 6.9, 5.25
    fig = plt.figure(figsize=(W, Hfig), dpi=300)
    mw = 0.478
    mh = mw * W * 511 / 789 / Hfig
    top = 0.905
    titles = ['(a) Map built from the fused pose', '(b) Map built from visual odometry alone']
    for i, (img, ttl) in enumerate(zip(maps, titles)):
        x0 = 0.012 + i * (mw + 0.02)
        ax = fig.add_axes([x0, top - mh, mw, mh])
        ax.imshow(img, interpolation='lanczos')
        ax.axis('off')
        fig.text(x0, top + 0.052, ttl, fontsize=10, weight='bold', va='bottom')
        fig.text(x0, top + 0.012, 'map error %.2f m' % map_rms[i], fontsize=9.5, va='bottom',
                 color=C_FUSED if i == 0 else C_RAW, weight='bold')
    # colour bar: the still's scale is viridis from 0 to 0.5 m, saturating above
    cax = fig.add_axes([0.30, top - mh - 0.048, 0.40, 0.022])
    g = np.linspace(0, 1, 256)[None, :]
    cax.imshow(g, aspect='auto', cmap='viridis', extent=[0, 0.5, 0, 1])
    cax.set_yticks([])
    cax.set_xticks([0, 0.1, 0.2, 0.3, 0.4, 0.5])
    cax.set_xticklabels(['0', '0.1', '0.2', '0.3', '0.4', '0.5 or more'])
    cax.tick_params(length=2, width=0.6, labelsize=8)
    for s in cax.spines.values():
        s.set_linewidth(0.4)
    fig.text(0.50, top - mh - 0.105, 'Distance from each mapped point to the true surface (m)',
             ha='center', va='top', fontsize=8.5)
    fig.text(0.288, top - mh - 0.037, 'accurate', ha='right', va='center', fontsize=8.5, color=MUTED)
    # (c) height error of the two poses
    b = fig.add_axes([0.075, 0.085, 0.905, 0.235])
    b.plot(t, rv, color=C_RAW, lw=1.8)
    b.plot(t, fv, color=C_FUSED, lw=1.8)
    b.set_xlim(0, t[-1])
    b.set_ylim(-0.6, 7.6)
    b.set_xticks(range(0, 271, 30))
    b.set_xlabel('Time in flight (s)')
    b.set_ylabel('Height error of the pose (m)')
    b.yaxis.grid(True, color=GRID, lw=0.5)
    b.set_axisbelow(True)
    clean(b)
    b.set_title('(c) Height error of the pose each map was built from', loc='left', fontsize=10, weight='bold',
                x=0.0, pad=6)
    b.text(6, 6.9, 'Visual odometry alone: %.1f m too high by the end' % rv[-1],
           color=C_RAW, fontsize=8.5, ha='left', va='top', weight='bold')
    b.text(t[-1] - 4, 0.6, 'Fused with the rangefinder: within %.2f m throughout' % np.abs(fv).max(),
           color=C_FUSED, fontsize=8.5, ha='right', va='bottom', weight='bold')
    fig.savefig(os.path.join(out, 'sim_fault_ablation.png'), dpi=300, facecolor='white')
    plt.close(fig)
    return dict(map_rms=map_rms, end_v=(float(fv[-1]), float(rv[-1])), max_abs_fv=float(np.abs(fv).max()))


def team_grid(tables, label, t_s):
    """Team map at t_s after the last Offboard entry: 0 unmapped, 1 vehicle 1 first, 3 vehicle 3 first.
    Each vehicle's grid is in its own frame (x forward from its start); the frames are joined on
    the fence, whose box in each own frame is in the run's json."""
    M = os.path.join(tables, 'campaign_v4', 'B', 'metrics')
    j = json.load(open(os.path.join(M, 'b_%s.json' % label)))
    t0 = j['t0_sim_s']
    first = None
    who = None
    for vid in ('1', '3'):
        z = np.load(os.path.join(M, 'firstmapped_%s_%s.npz' % (label, vid)))
        f, x0, y0, c = z['first_sim_s'], float(z['x0']), float(z['y0']), float(z['cell'])
        assert c == 0.25 and f.shape == (400, 640)
        ymin = j['vehicles'][vid]['fence_bbox_own'][2]
        # window: x -8..47 m, lateral -6..41 m in the team frame (fence = 0..35 in both)
        i0 = int(round((-8.0 - x0) / c)); i1 = int(round((47.0 - x0) / c))
        k0 = int(round((ymin - 6.0 - y0) / c)); k1 = int(round((ymin + 41.0 - y0) / c))
        sub = f[i0:i1, k0:k1] - t0
        if first is None:
            first, who = sub.copy(), np.full(sub.shape, int(vid))
        else:
            better = sub < first
            first[better] = sub[better]
            who[better] = int(vid)
    g = np.where(first <= t_s, who, 0)
    starts = {vid: (0.0, -j['vehicles'][vid]['fence_bbox_own'][2]) for vid in ('1', '3')}
    fence = g[int(8 / 0.25):int(43 / 0.25), int(6 / 0.25):int(41 / 0.25)]
    return g, starts, float((fence > 0).mean()), j


def replica(tables, out, label='v4F_nb_slope_n2_floor2p4_s2', other='v4F_nb_slope_n2_floor2p4_s1'):
    M = os.path.join(tables, 'campaign_v4', 'B', 'metrics')
    cmap = ListedColormap(['#ffffff', C_V1, '#ffffff', C_V3])
    fig = plt.figure(figsize=(6.9, 4.75), dpi=300)
    shares = []
    for n, T in enumerate((60, 180, 360)):
        g, starts, share, j = team_grid(tables, label, T)
        shares.append(share)
        ax = fig.add_axes([0.012 + n * 0.331, 0.415, 0.315, 0.315 * 6.9 / 4.75 * 55 / 47])
        # rows = forward (x), columns = lateral; forward points up
        ax.imshow(g, origin='lower', cmap=cmap, vmin=0, vmax=3, interpolation='nearest',
                  extent=[-6, 41, -8, 47], alpha=0.78)
        ax.plot([0, 35, 35, 0, 0], [0, 0, 35, 35, 0], color=INK, lw=1.0)
        for vid, col in (('1', C_V1), ('3', C_V3)):
            ax.plot([starts[vid][1]], [starts[vid][0]], 'o', ms=5, mfc=col, mec='white', mew=0.9, zorder=5)
        ax.set_xlim(41, -6)          # lateral axis is positive to the left; vehicle 3 starts on the right
        ax.set_ylim(-8, 47)
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color(GRID)
        ax.set_title('(%s) %d s: %d%% mapped' % ('abc'[n], T, round(100 * share)), loc='left', fontsize=9.5,
                     weight='bold', pad=4)
        if n == 0:
            ax.plot([33, 23], [29.5, 29.5], color=INK, lw=2)
            ax.text(28, 30.3, '10 m', ha='center', va='bottom', fontsize=8)
            ax.text(17.5, 36.2, 'geofence, 35 m by 35 m', ha='center', va='bottom', fontsize=8)
            ax.annotate('', xy=(38.2, 14), xytext=(38.2, 3), arrowprops=dict(arrowstyle='->', color=INK, lw=0.9))
            ax.text(39.6, 8.5, 'forward', rotation=90, ha='center', va='center', fontsize=8)
            ax.text(16, 30.6, 'vehicle 1', color=C_V1, fontsize=9, weight='bold', va='center', ha='left')
            ax.text(16, 26.9, 'vehicle 3', color=C_V3, fontsize=9, weight='bold', va='center', ha='left')
    # (d) share of the fenced area mapped against time, both runs
    b = fig.add_axes([0.075, 0.095, 0.905, 0.255])
    for lab, ls, name in ((label, '-', 'run 2'), (other, (0, (4, 2)), 'run 1')):
        r = rows(os.path.join(M, 'coverage_%s.csv' % lab))
        t = np.array([float(x['t_s_since_all_offboard']) for x in r])
        c = 100 * np.array([float(x['fence_share_under_team_map']) for x in r])
        if lab == other:
            keep = t <= 330          # the visual tracker of one vehicle failed at 330 s in this run
            t, c = t[keep], c[keep]
            b.plot([t[-1]], [c[-1]], 'x', color=INK, ms=6, mew=1.4)
            b.text(t[-1], c[-1] - 7, 'tracker failure at 330 s', fontsize=8, ha='center', va='top')
            b.text(118, 78, 'run 1', fontsize=8.5, ha='right', va='bottom')
        else:
            b.text(124, 49, 'run 2', fontsize=8.5, ha='left', va='top')
        b.plot(t, c, color=INK, lw=1.6, ls=ls)
    b.set_xlim(0, 362)
    b.set_ylim(0, 104)
    b.set_xticks(range(0, 361, 60))
    b.set_yticks(range(0, 101, 25))
    b.set_xlabel('Time since both vehicles entered offboard mode (s)')
    b.set_ylabel('Mapped (%)')
    b.yaxis.grid(True, color=GRID, lw=0.5)
    b.set_axisbelow(True)
    clean(b)
    b.set_title('(d) Share of the fenced area under the team map', loc='left', fontsize=9.5, weight='bold',
                x=0.0, pad=5)
    fig.savefig(os.path.join(out, 'sim_replica.png'), dpi=300, facecolor='white')
    plt.close(fig)
    return shares, {v: {k: j['vehicles'][v][k] for k in ('ahead_m', 'goals', 'median_hop_m')} for v in ('1', '3')}, j['fence_coverage']


def main():
    tables, stills, out = sys.argv[1:4]
    os.makedirs(out, exist_ok=True)
    print('fault ablation:', fault_ablation(stills, out))
    print('replica:', replica(tables, out))


if __name__ == '__main__':
    main()
