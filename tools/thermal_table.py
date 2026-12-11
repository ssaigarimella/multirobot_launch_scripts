#!/usr/bin/env python3
"""thermal_table.py - steady-state table from the logs of thermal_bench.sh.

    python3 tools/thermal_table.py reports/thermal/bench_2026-11-17 [--steady 240] [--csv out.csv]

Reads <dir>/<drone>/thermal_*.csv and rates_*.csv. A phase is a run of rows
with one label and one power mode; its steady value is the mean over the last
`--steady` seconds. Rows labelled transition / *_failed / none are ignored.
Prints one line per vehicle and phase, then the mean and range over vehicles.
"""
import csv
import glob
import os
import statistics as st
import sys

PMODE = {'0000': 'MAXN', '0001': '10W', '0002': '15W', '0003': '25W'}
THROTTLE_C = 99.0


def load(path):
    with open(path, errors='replace') as f:
        return [r for r in csv.DictReader(l.replace('\0', '') for l in f)]


def fl(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float('nan')


def mean(xs):
    xs = [x for x in xs if x == x]
    return st.mean(xs) if xs else float('nan')


def blocks(rows):
    """Consecutive rows with the same (phase, pmode)."""
    out, cur, key = [], [], None
    for r in rows:
        k = (r['phase'], r['pmode'])
        if k != key:
            if cur:
                out.append((key, cur))
            cur, key = [], k
        cur.append(r)
    if cur:
        out.append((key, cur))
    return out


def slope_per_min(t, y):
    n = len(t)
    if n < 10:
        return float('nan')
    mt, my = sum(t) / n, sum(y) / n
    den = sum((a - mt) ** 2 for a in t)
    return 60.0 * sum((a - mt) * (b - my) for a, b in zip(t, y)) / den if den else float('nan')


def mapper_stats(path):
    """Blocks the mapper printed when it was ended cleanly at the end of a phase:
    [(t_unix, phase, pmode, {'depth': Hz, 'esdf': Hz, 'depth_delay': s})]."""
    out, cur = [], None
    if not os.path.exists(path):
        return out
    for line in open(path, errors='replace'):
        line = line.replace('\0', '')
        if line.startswith('###'):
            f = line.split()
            cur = dict(t=float(f[1]), phase=f[2], pmode=f[3].split(':')[-1])
            out.append(cur)
            continue
        if cur is None:
            continue
        body = line.split('] ', 1)[-1].split()
        if len(body) == 3:
            try:
                v = float(body[2])
            except ValueError:
                continue
            key = {'ros/depth': 'depth', 'ros/update_esdf': 'esdf',
                   'ros/depth_image_integration': 'depth_delay'}.get(body[0])
            if key:
                cur[key] = v
    return out


def analyse(d, steady):
    res = []
    for drone in sorted(os.listdir(d)):
        tf = sorted(glob.glob(os.path.join(d, drone, 'thermal_*.csv')))
        if not tf:
            continue
        rows = [r for p in tf for r in load(p)]
        rates = [r for p in sorted(glob.glob(os.path.join(d, drone, 'rates_*.csv'))) for r in load(p)]
        rt = [(fl(r['t_unix']), fl(r['dt_s']), fl(r['n_vo']), fl(r['n_depth']), fl(r['n_esdf'])) for r in rates]
        ms = mapper_stats(os.path.join(d, drone, 'mapper_%s_stats.txt' % drone))
        for (phase, pmode), blk in blocks(rows):
            if phase in ('transition', 'none', '') or phase.endswith('_failed'):
                continue
            t1 = fl(blk[-1]['t_unix'])
            t0 = fl(blk[0]['t_unix'])
            win = [r for r in blk if fl(r['t_unix']) >= t1 - steady]
            tw = [fl(r['t_unix']) for r in win]
            tj = [fl(r['tj_c']) for r in win]
            sel = [x for x in rt if t1 - steady <= x[0] <= t1]
            dur = sum(x[1] for x in sel)
            thr = [max(fl(r['thr_cpu0']), fl(r['thr_cpu4']) if r['thr_cpu4'] else 0.0, fl(r['thr_gpu'])) for r in blk]
            thr_t = next((fl(r['t_unix']) - t0 for r, x in zip(blk, thr) if x > 0), None)
            # the mapper's own figures: the block kept within 15 min after this phase ended
            m = next((x for x in ms if x['phase'] == phase and x['pmode'] == pmode
                      and -15 <= x['t'] - t1 <= 900 and 'depth' in x), {})
            res.append(dict(
                drone=drone, phase=phase, pmode=PMODE.get(pmode, pmode), dur_s=t1 - t0,
                tj=mean(tj), tj_max=max(fl(r['tj_c']) for r in blk), tj_slope=slope_per_min(tw, tj),
                p_in=mean(fl(r['p_in_mw']) for r in win) / 1000.0,
                p_core=mean(fl(r['p_cpu_gpu_cv_mw']) for r in win) / 1000.0,
                p_soc=mean(fl(r['p_soc_mw']) for r in win) / 1000.0,
                cpu=mean(fl(r['cpu_busy_pct']) for r in win), gpu=mean(fl(r['gpu_load_pct']) for r in win),
                fan=mean(fl(r['fan_pwm']) for r in win),
                fmax_cpu=min(fl(r['fmax_cpu0_khz']) for r in blk) / 1000.0,
                fmax_gpu=min(fl(r['fmax_gpu_hz']) for r in blk) / 1e6,
                online=min(fl(r['cpu_online']) for r in blk),
                thr_at=thr_t,
                vo=sum(x[2] for x in sel) / dur if dur else float('nan'),
                depth=sum(x[3] for x in sel) / dur if dur else float('nan'),
                esdf=sum(x[4] for x in sel) / dur if dur else float('nan'),
                m_depth=m.get('depth', float('nan')), m_esdf=m.get('esdf', float('nan')),
                m_delay=1000.0 * m.get('depth_delay', float('nan'))))
    return res


NEEDS = {'full': ('vo', 'depth'), 'both': ('vo', 'depth'), 'vo_only': ('vo', 'depth'), 'map_only': ('depth',)}


def valid(r, steady):
    """A run counts when it lasted the steady window and the streams its
    configuration needs were alive (a mapper with no camera still ticks)."""
    if r['dur_s'] < steady:
        return False
    lim = dict(vo=10.0, depth=20.0)
    return all(r[k] >= lim[k] for k in NEEDS.get(r['phase'], ()))


def main():
    args = sys.argv[1:]
    steady = 240.0
    out_csv = None
    if '--steady' in args:
        steady = float(args[args.index('--steady') + 1])
    if '--csv' in args:
        out_csv = args[args.index('--csv') + 1]
    d = args[0]
    res = analyse(d, steady)
    hdr = ('phase', 'mode', 'drone', 'dur_s', 'tj', 'tj_max', 'slope', 'margin', 'P_in', 'P_core', 'P_soc',
           'cpu%', 'gpu%', 'fan', 'vo', 'depth', 'slice', 'throttle', 'm_depth', 'm_esdf', 'm_dly')
    print(('%-9s %-5s %-14s' + ' %7s' * 18) % hdr)
    order = []
    for r in res:
        k = (r['phase'], r['pmode'])
        if k not in order:
            order.append(k)
    for k in order:
        allk = [r for r in res if (r['phase'], r['pmode']) == k]
        grp = [r for r in allk if valid(r, steady)]
        for r in allk:
            if not valid(r, steady):
                print('%-9s %-5s %-14s %7.0f   -- not counted (too short, or camera/odometry not running)' % (
                    r['phase'], r['pmode'], r['drone'], r['dur_s']))
        for r in grp:
            print('%-9s %-5s %-14s %7.0f %7.1f %7.1f %+7.2f %7.1f %7.2f %7.2f %7.2f %7.0f %7.0f %7.0f %7.1f %7.1f %7.2f %7s %7.1f %7.1f %7.0f' % (
                r['phase'], r['pmode'], r['drone'], r['dur_s'], r['tj'], r['tj_max'], r['tj_slope'],
                THROTTLE_C - r['tj'], r['p_in'], r['p_core'], r['p_soc'], r['cpu'], r['gpu'], r['fan'],
                r['vo'], r['depth'], r['esdf'], 'none' if r['thr_at'] is None else '%.0fs' % r['thr_at'],
                r['m_depth'], r['m_esdf'], r['m_delay']))
        if len(grp) > 1:
            def mr(key):
                # one value per vehicle (mean of its runs), then mean and range over vehicles
                per = {}
                for r in grp:
                    if r[key] == r[key]:
                        per.setdefault(r['drone'], []).append(r[key])
                v = [st.mean(x) for x in per.values()]
                return '%.1f (%.1f-%.1f, n=%d)' % (st.mean(v), min(v), max(v), len(v)) if v else '-'
            print('   => %s %s, %d runs:  tj %s C   P_in %s W   P_core %s W   vo %s Hz   depth integrated %s Hz   esdf %s Hz' % (
                k[0], k[1], len(grp), mr('tj'), mr('p_in'), mr('p_core'), mr('vo'), mr('m_depth'), mr('m_esdf')))
    if out_csv:
        with open(out_csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(res[0].keys()))
            w.writeheader()
            for r in res:
                w.writerow({k: ('%.3f' % v if isinstance(v, float) else v) for k, v in r.items()})
        print('wrote', out_csv)


if __name__ == '__main__':
    main()
