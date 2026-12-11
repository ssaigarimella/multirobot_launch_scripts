import csv, glob, os, time
L = '/mnt/nova_ssd/workspaces/isaac_ros-dev/experiment_logs'
fs = sorted(glob.glob(L + '/vio_health_2026*.csv'), key=os.path.getmtime)[-6:]
for f in fs:
    ev = []; n = 0; t0 = t1 = None
    for r in csv.DictReader(l.replace('\0', '') for l in open(f, errors='replace')):
        try: t = float(r['t']); j = float(r['max_jump_m'] or 0)
        except (ValueError, TypeError, KeyError): continue
        t0 = t0 or t; t1 = t
        if r['event'] == 'tick':
            n += 1
            if j >= 0.05: ev.append((t, j))
    if not n: continue
    big = [e for e in ev if e[1] >= 0.3]
    print('%s %s %5.0f min: ticks with a step >= 0.05 m: %d, >= 0.3 m: %d, largest %.2f m' % (
        os.path.basename(f), time.strftime('%m-%d %H:%M', time.localtime(t0)), (t1 - t0) / 60, len(ev), len(big), max([e[1] for e in ev] or [0])))
    if ev and f == fs[-1]:
        print('   today, time and size: ' + '  '.join('%s %.2f' % (time.strftime('%H:%M:%S', time.localtime(t)), j) for t, j in ev[:60]))
    if len(big) >= 5:
        h = {}
        for t, j in big: h[int(t % 60) // 5 * 5] = h.get(int(t % 60) // 5 * 5, 0) + 1
        print('   second-of-minute histogram of the >= 0.3 m steps: ' + ' '.join('%02d:%d' % kv for kv in sorted(h.items())))
