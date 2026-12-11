#!/usr/bin/env python3
"""lora_tdma_figure.py - the two plots under the schedule diagram of the
paper's coordination-link figure, from the event simulation of the radio
firmware (tests/lora_tdma_sim.py, v7.5 rules).

    python3 viz/lora_tdma_figure.py [--trials 20000] [--out reports/paper/figures]

Left: interval between updates from one teammate against team size. The team
is complete and on a common frame; each packet is lost at each receiver with
probability LOSS on top of collisions (99.7 % delivery measured in flight on
2026-11-13). The contention baseline sends the same packets, one per vehicle
per cycle length, at a random time in each cycle instead of in a slot.
Right: time to a common frame after two synchronized pairs meet with the two
middle radios transmitting at the same time (chain: each radio hears only its
neighbors), as the fraction of trials still without a common frame.

Writes <out>/tdma_interval_recovery.pdf (and .png) and tdma_interval_recovery.json
with every number that is plotted or quoted.
"""
import argparse
import json
import math
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import lora_tdma_sim as sim  # noqa: E402

LOSS = 0.003                       # 1 - delivery ratio measured in flight, 2026-11-13
TEAMS = (2, 4, 8, 16, 32)
INTERVALS = 200000                 # intervals aimed at per team size


def pct(v, q):
    v = np.sort(np.asarray(v, dtype=float))
    return float(v[min(len(v) - 1, int(q * len(v)))])


def tdma_intervals(n, seed):
    """Per-pair update intervals [ms] in a complete, synchronized team of n."""
    old = sim.NUM_NODES
    sim.NUM_NODES = n
    try:
        cyc = n * sim.SLOT + sim.GUARD
        cycles = max(500, math.ceil(INTERVALS / (n * (n - 1))))
        tr = {}
        sim.trial(n, 'v7.5', random.Random(seed), horizon=cycles * cyc, scenario='steady',
                  topology='full', loss=LOSS, trace=tr)
    finally:
        sim.NUM_NODES = old
    iv = []
    for r, heard in tr['heard'].items():
        for s, t in heard.items():
            iv.extend(np.diff(t))
    tx = sorted((a, b) for a, b, *_ in tr['txlog'])
    overlaps = sum(1 for (a0, b0), (a1, b1) in zip(tx, tx[1:]) if a1 < b0)
    changes = sum(1 for e in tr['events'] if e[1] in ('reroll', 'adopt'))
    return np.asarray(iv, dtype=float), cyc, dict(cycles=cycles, packets=len(tx), overlapping=overlaps,
                                                  frame_changes=changes,
                                                  skipped=sum(1 for e in tr['events'] if e[1] == 'skip'))


def aloha_intervals(n, seed):
    """Same packets (one of AIRTIME ms per vehicle per cycle length), each sent at
    a uniformly random time in its cycle. Half-duplex, everyone in range: a
    packet that overlaps any other packet is received by nobody."""
    rng = np.random.default_rng(seed)
    cyc = n * sim.SLOT + sim.GUARD
    cycles = max(2000, math.ceil(INTERVALS / (n * (n - 1)) * 4))
    start = (np.arange(cycles)[None, :] * cyc + rng.uniform(0, cyc, size=(n, cycles)))
    flat = np.sort(start.ravel())
    clear_after = np.append(flat[1:] - flat[:-1] >= sim.AIRTIME, True)
    clear_before = np.insert(flat[1:] - flat[:-1] >= sim.AIRTIME, 0, True)
    ok = dict(zip(flat.tolist(), (clear_after & clear_before).tolist()))
    iv, delivered = [], 0
    for s in range(n):
        t = np.sort(start[s])
        good = t[np.fromiter((ok[x] for x in t.tolist()), dtype=bool, count=len(t))]
        delivered += len(good)
        for r in range(n):
            if r == s:
                continue
            got = good[rng.random(len(good)) >= LOSS]
            iv.extend(np.diff(got))
    return np.asarray(iv, dtype=float), delivered / float(n * cycles)


def common_frame_time(tr):
    """Time [ms] from which every radio's frame coincides for the rest of the run."""
    cyc = tr['cycle']
    ep = list(tr['epochs0'])
    same = lambda e: len({x % cyc for x in e}) == 1
    t_ok = 0 if same(ep) else None
    for ev in tr['events']:
        if ev[1] in ('reroll', 'adopt'):
            ep[ev[2]] = ev[3]
            if same(ep):
                t_ok = ev[0] if t_ok is None else t_ok
            else:
                t_ok = None
    return t_ok


def recovery_times(trials, seed, scenario='split', topology='chain', n=4):
    """Sorted times to a common frame [s], the number of trials that never got
    one, and per trial the time of the first frame change (the overlap is
    broken) and the time from there to the common frame."""
    rng = random.Random(seed)
    out, never, first, rest, kinds = [], 0, [], [], {}
    for _ in range(trials):
        tr = {}
        sim.trial(n, 'v7.5', rng, scenario=scenario, topology=topology, trace=tr)
        t = common_frame_time(tr)
        if t is None:
            never += 1
            continue
        out.append(t / 1000.0)
        ch = [e for e in tr['events'] if e[1] in ('adopt', 'reroll')]
        if ch:
            k = '%s by radio %d' % (ch[0][1], ch[0][2]) + (' from radio %d' % ch[0][4] if ch[0][1] == 'adopt' else '')
            kinds[k] = kinds.get(k, 0) + 1
            first.append(ch[0][0] / 1000.0)
            rest.append((t - ch[0][0]) / 1000.0)
    return np.sort(np.asarray(out)), never, dict(
        first_change=kinds, first_median=pct(first, .5), first_mean=float(np.mean(first)),
        rest_median=pct(rest, .5), rest_mean=float(np.mean(rest)), rest_p99=pct(rest, .99), rest_max=float(np.max(rest)))


def compute(trials):
    d = dict(loss=LOSS, slot_ms=sim.SLOT, guard_ms=sim.GUARD, airtime_ms=sim.AIRTIME, teams=[])
    for n in TEAMS:
        iv, cyc, info = tdma_intervals(n, 100 + n)
        al, al_deliv = aloha_intervals(n, 200 + n)
        d['teams'].append(dict(
            n=n, cycle_ms=cyc, tdma=dict(intervals=len(iv), mean=float(iv.mean()), median=pct(iv, .5),
                                         p99=pct(iv, .99), p999=pct(iv, .999), max=float(iv.max()), **info),
            aloha=dict(intervals=len(al), delivered=al_deliv, mean=float(al.mean()), median=pct(al, .5),
                       p99=pct(al, .99), max=float(al.max()))))
        print('n=%2d cycle %4d ms | TDMA median %.0f p99 %.0f p99.9 %.0f max %.0f (%d intervals, %d overlapping packets, %d frame changes, %d skipped) '
              '| contention delivered %.0f%% median %.0f p99 %.0f' % (
                  n, cyc, pct(iv, .5), pct(iv, .99), pct(iv, .999), iv.max(), len(iv), info['overlapping'],
                  info['frame_changes'], info['skipped'], 100 * al_deliv, pct(al, .5), pct(al, .99)), flush=True)
    recovery(d, trials)
    return d


def recovery(d, trials):
    rec, never, stages = recovery_times(trials, 7)
    cyc4 = sim.NUM_NODES * sim.SLOT + sim.GUARD
    p = (1.0 / sim.LISTEN_SKIP_N) * (1.0 - 1.0 / sim.LISTEN_SKIP_N)
    d['recovery'] = dict(trials=trials, never=never, cycle_ms=cyc4, model_p=p,
                         model_halving_s=cyc4 / 1000.0 * math.log(0.5) / math.log(1 - p),
                         median=pct(rec, .5), p90=pct(rec, .9), p95=pct(rec, .95), p99=pct(rec, .99),
                         p999=pct(rec, .999), max=float(rec.max()), stages=stages, times=rec.tolist())
    # tail slope of the simulation between 30 % and 0.3 % not yet recovered
    s = 1.0 - (np.arange(len(rec)) + 1) / float(len(rec))
    m = (s < 0.3) & (s > 0.003)
    k = np.polyfit(rec[m], np.log(s[m]), 1)[0]
    d['recovery']['sim_halving_s'] = float(math.log(0.5) / k)
    print('recovery (split, chain, 4 radios): never %d/%d | median %.2f s p95 %.2f p99 %.2f p99.9 %.2f max %.2f | halving time: sim %.2f s, one-stage model %.2f s (p=%.3f per cycle)' % (
        never, trials, d['recovery']['median'], d['recovery']['p95'], d['recovery']['p99'], d['recovery']['p999'],
        d['recovery']['max'], d['recovery']['sim_halving_s'], d['recovery']['model_halving_s'], p), flush=True)
    print('   first frame change: %s; median %.2f s mean %.2f s | from there to the common frame: mean %.2f s, 99th %.2f, max %.2f' % (
        stages['first_change'], stages['first_median'], stages['first_mean'], stages['rest_mean'],
        stages['rest_p99'], stages['rest_max']), flush=True)


# categorical slots 1-2 of the validated palette used for every paper figure
# (viz/fleet_player.py), ink and grid likewise
BLUE, ORANGE = '#2a78d6', '#eb6834'
INK, INK2, GRIDC = '#0b0b0b', '#52514e', '#e6e5e1'


def fmt_ms(v):
    return '%.0f ms' % v if v < 1000 else '%.1f s' % (v / 1000.0)


def plot(d, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FixedLocator, NullLocator

    plt.rcParams.update({'font.size': 8, 'axes.titlesize': 9, 'axes.labelsize': 8, 'pdf.fonttype': 42,
                         'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                         'ytick.color': INK2, 'text.color': INK, 'axes.linewidth': 0.6})
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.0, 2.95), gridspec_kw=dict(wspace=0.38))

    # ---- left: update interval against team size (one axis, log-log) ----
    n = [t['n'] for t in d['teams']]
    cyc = [t['cycle_ms'] for t in d['teams']]
    p99 = [t['tdma']['p99'] for t in d['teams']]
    p999 = [t['tdma']['p999'] for t in d['teams']]
    al99 = [t['aloha']['p99'] for t in d['teams']]
    a.plot(n, al99, color=ORANGE, lw=1.5, marker='s', ms=5, mec='white', mew=0.8,
           label='Random send times, 99th percentile')
    a.plot(n, p999, color=BLUE, lw=1.2, ls=(0, (4, 2)), marker='o', ms=5, mfc='white', mec=BLUE, mew=1.2,
           label='Schedule, 99.9th percentile')
    a.plot(n, p99, color=BLUE, lw=0, marker='o', ms=5, mec='white', mew=0.8,
           label='Schedule, median and 99th percentile', zorder=3)
    a.plot(n, cyc, color=INK, lw=1.0, label=r'Cycle length $n\tau+g$', zorder=2)
    a.set_xscale('log', base=2)
    a.set_yscale('log')
    a.set_xticks(n)
    a.set_xticklabels([str(x) for x in n])
    a.xaxis.set_minor_locator(NullLocator())
    a.set_xlim(1.7, 60)
    a.set_ylim(70, 150000)
    a.yaxis.set_major_locator(FixedLocator([100, 1000, 10000, 100000]))
    a.set_yticklabels(['100 ms', '1 s', '10 s', '100 s'])
    a.yaxis.set_minor_locator(FixedLocator([200, 300, 500, 2000, 3000, 5000, 20000, 30000, 50000]))
    a.tick_params(which='minor', length=2, labelleft=False)
    a.grid(True, which='major', axis='y', color=GRIDC, lw=0.6)
    a.set_axisbelow(True)
    for sp in ('top', 'right'):
        a.spines[sp].set_visible(False)
    a.set_xlabel('Team size $n$')
    a.set_ylabel('Interval between updates\nfrom one teammate')
    a.set_title('Update interval against team size', color=INK)
    # values at the largest team, in ink beside the marks
    for v in (al99[-1], p999[-1], p99[-1]):
        a.annotate(fmt_ms(v), (n[-1], v), xytext=(6, 0), textcoords='offset points', va='center',
                   fontsize=7.5, color=INK)
    a.legend(loc='upper left', frameon=False, fontsize=7, handlelength=2.2, borderaxespad=0.2,
             labelspacing=0.35)

    # ---- right: fraction of trials still without a common frame ----
    r = d['recovery']
    t = np.asarray(r['times'])
    surv = 1.0 - np.arange(1, len(t) + 1) / float(len(t))
    floor = 0.5 / len(t)
    tm = np.linspace(0, 26, 300)
    model = (1.0 - r['model_p']) ** (tm * 1000.0 / r['cycle_ms'])
    b.plot(tm, model, color=INK2, lw=1.0, ls=(0, (4, 2)),
           label='First hearing only')
    b.step(np.concatenate([[0.0], t]), np.concatenate([[1.0], np.maximum(surv, floor)]), where='post',
           color=BLUE, lw=1.5, label='Simulation, %s trials' % format(r['trials'], ','))
    b.set_yscale('log')
    b.set_ylim(1e-4, 1.6)
    b.set_xlim(0, 26)
    b.yaxis.set_major_locator(FixedLocator([1, 0.1, 0.01, 0.001, 0.0001]))
    b.set_yticklabels(['100 %', '10 %', '1 %', '0.1 %', '0.01 %'])
    b.yaxis.set_minor_locator(NullLocator())
    b.set_xticks([0, 5, 10, 15, 20, 25])
    b.grid(True, which='major', axis='y', color=GRIDC, lw=0.6)
    b.set_axisbelow(True)
    for sp in ('top', 'right'):
        b.spines[sp].set_visible(False)
    b.set_xlabel('Time since the two pairs met (s)')
    b.set_ylabel('Trials still without\na common frame')
    b.set_title('Time to a common frame', color=INK)
    for q, key, txt in ((0.5, 'median', 'half within %.1f s'), (0.01, 'p99', '99 %% within %.1f s')):
        b.plot([r[key]], [q], marker='o', ms=5, color=BLUE, mec='white', mew=0.8, zorder=4)
        b.annotate(txt % r[key], (r[key], q), xytext=(7, 4), textcoords='offset points', fontsize=7.5,
                   color=INK, va='bottom')
    b.legend(loc='lower left', frameon=False, fontsize=7, handlelength=2.2, borderaxespad=0.4)

    fig.subplots_adjust(left=0.135, right=0.985, top=0.9, bottom=0.165)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(out, 'tdma_interval_recovery.' + ext), dpi=220, facecolor='white')
    plt.close(fig)
    print('wrote', os.path.join(out, 'tdma_interval_recovery.pdf'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=20000)
    ap.add_argument('--out', default=os.path.join(ROOT, 'reports', 'paper', 'figures'))
    ap.add_argument('--replot', action='store_true', help='reuse the saved numbers')
    ap.add_argument('--recovery-only', action='store_true',
                    help='reuse the saved interval numbers, rerun the recovery trials')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    js = os.path.join(a.out, 'tdma_interval_recovery.json')
    if a.replot and os.path.exists(js):
        d = json.load(open(js))
    elif a.recovery_only and os.path.exists(js):
        d = json.load(open(js))
        recovery(d, a.trials)
        json.dump(d, open(js, 'w'))
    else:
        d = compute(a.trials)
        json.dump(d, open(js, 'w'))
    plot(d, a.out)


if __name__ == '__main__':
    main()
