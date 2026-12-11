#!/usr/bin/env python3
"""lora_tdma_table.py - the numbers of the paper's table "Coordination schedule
in the event simulation as a function of team size" (tab:tdma), from the event
simulation of the radio firmware (tests/lora_tdma_sim.py, v7.5 rules, the same
model and channel as viz/lora_tdma_figure.py).

    python3 viz/lora_tdma_table.py [--trials 2000] [--out reports/paper/figures]

For each team size n (firmware compiled for n radios, every radio in range of
every other, each packet lost at each receiver with probability LOSS):

  collisions   packets that overlap another packet, (a) in a long run of a team
               on a common frame, (b) in the cold starts below, counted from the
               moment the team has a common frame
  latency      wait from a message becoming ready at a uniformly random instant
               to the start of its sender's next transmission (the quantity the
               bound n*tau + g is about); reception follows AIRTIME ms later
  convergence  every radio powers up at its own random phase; cycles until all
               share one frame for the rest of the 60 s run

Writes <out>/tdma_table.json and prints the table rows.
"""
import argparse
import bisect
import json
import math
import os
import random
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'viz'))
import lora_tdma_sim as sim  # noqa: E402
from lora_tdma_figure import LOSS, common_frame_time, pct  # noqa: E402

TEAMS = (2, 4, 8)
STEADY_CYCLES = 20000
READY_SAMPLES = 200000


def overlapping(tx, t_from=-1.0):
    """Packets, among those starting after t_from, that overlap another. (A
    packet that starts at the very instant the last radio adopts the frame was
    still sent on the old one.)"""
    tx = sorted((a, b) for a, b in tx if a > t_from)
    bad = set()
    for i, ((a0, b0), (a1, b1)) in enumerate(zip(tx, tx[1:])):
        if a1 < b0:
            bad.update((i, i + 1))
    return len(bad), len(tx)


def steady(n, seed):
    cyc = n * sim.SLOT + sim.GUARD
    tr = {}
    sim.trial(n, 'v7.5', random.Random(seed), horizon=STEADY_CYCLES * cyc, scenario='steady',
              topology='full', loss=LOSS, trace=tr)
    tx = [(a, b) for a, b, *_ in tr['txlog']]
    n_bad, n_tx = overlapping(tx)
    # wait for the slot: ready instants uniform over the run, per sender
    rng = np.random.default_rng(seed)
    waits = []
    for s in range(n):
        starts = [a for a, b, sid, *_ in tr['txlog'] if sid == s]
        ready = rng.uniform(starts[0], starts[-2], size=READY_SAMPLES // n)
        nxt = [starts[bisect.bisect_left(starts, r)] for r in ready.tolist()]
        waits.extend((np.asarray(nxt) - ready).tolist())
    waits = np.asarray(waits)
    heard = sum(len(t) for h in tr['heard'].values() for t in h.values())
    return dict(cycles=STEADY_CYCLES, packets=n_tx, overlapping=n_bad,
                delivered=heard / float(n_tx * (n - 1)),
                frame_changes=sum(1 for e in tr['events'] if e[1] in ('reroll', 'adopt')),
                skipped=sum(1 for e in tr['events'] if e[1] == 'skip'),
                wait_mean=float(waits.mean()), wait_max=float(waits.max()), wait_samples=len(waits))


def cold(n, trials, seed):
    cyc = n * sim.SLOT + sim.GUARD
    rng = random.Random(seed)
    rounds, never, bad_after, tx_after = [], 0, 0, 0
    for _ in range(trials):
        tr = {}
        broken, _ = sim.trial(n, 'v7.5', rng, scenario='cold', topology='full', loss=LOSS, trace=tr)
        t = common_frame_time(tr)
        if t is None or broken:
            never += 1
            continue
        rounds.append(t / float(cyc))
        b, k = overlapping([(a, b) for a, b, *_ in tr['txlog']], t_from=t)
        bad_after += b
        tx_after += k
    r = np.asarray(rounds)
    return dict(trials=trials, never=never, median=pct(r, .5), mean=float(r.mean()), p90=pct(r, .9),
                p95=pct(r, .95), p99=pct(r, .99), max=float(r.max()),
                within_1=float((r <= 1.0).mean()), within_2=float((r <= 2.0).mean()),
                overlapping_after=bad_after, packets_after=tx_after)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=2000)
    ap.add_argument('--out', default=os.path.join(ROOT, 'reports', 'paper', 'figures'))
    a = ap.parse_args()
    d = dict(loss=LOSS, slot_ms=sim.SLOT, guard_ms=sim.GUARD, airtime_ms=sim.AIRTIME, version='v7.5', teams=[])
    old = sim.NUM_NODES
    try:
        for n in TEAMS:
            sim.NUM_NODES = n
            cyc = n * sim.SLOT + sim.GUARD
            s = steady(n, 300 + n)
            c = cold(n, a.trials, 400 + n)
            d['teams'].append(dict(n=n, cycle_ms=cyc, steady=s, cold=c))
            print('n=%d cycle %d ms | common frame: %d packets, %d overlapping, delivered %.4f, wait mean %.1f max %.1f ms '
                  '| cold start x%d: never %d, cycles median %.2f mean %.2f p90 %.1f p99 %.1f max %.1f, '
                  'within 1 cycle %.1f%%, 2 cycles %.1f%%; after: %d overlapping of %d packets' % (
                      n, cyc, s['packets'], s['overlapping'], s['delivered'], s['wait_mean'], s['wait_max'],
                      c['trials'], c['never'], c['median'], c['mean'], c['p90'], c['p99'], c['max'],
                      100 * c['within_1'], 100 * c['within_2'], c['overlapping_after'], c['packets_after']), flush=True)
    finally:
        sim.NUM_NODES = old
    os.makedirs(a.out, exist_ok=True)
    js = os.path.join(a.out, 'tdma_table.json')
    json.dump(d, open(js, 'w'), indent=1)
    print('wrote', js)


if __name__ == '__main__':
    main()
