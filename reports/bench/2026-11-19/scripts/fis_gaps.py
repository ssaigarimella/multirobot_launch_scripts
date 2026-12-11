import glob, os, re, time
L = '/mnt/nova_ssd/workspaces/isaac_ros-dev/experiment_logs'
fs = sorted(glob.glob(L + '/pane_fleet_tab3_*.log'), key=os.path.getsize)
f = fs[-1]                                   # the long run
data = open(f, 'rb').read()
t = [float(m.group(1)) for m in re.finditer(rb'\[(\d{10}\.\d+)\] \[frontier_info_structure\]: FIS: ', data)]
g = [b - a for a, b in zip(t, t[1:])]
tot = t[-1] - t[0]
print('%s %.1f h, %d updates' % (os.path.basename(f), tot / 3600, len(t)))
for lim in (3, 10, 20, 30, 45):
    sel = [x for x in g if x > lim]
    print('  gaps > %2d s: %5d  (one per %.1f min), %.1f %% of the time inside such a gap' % (lim, len(sel), tot / 60 / max(len(sel), 1), 100 * sum(sel) / tot))
# what else is in the log around timeouts
other = {}
for m in re.finditer(rb'\[frontier_info_structure\]: ([^\n\r]{0,60})', data):
    k = re.sub(rb'[\d.]+', b'#', m.group(1))[:50]
    other[k] = other.get(k, 0) + 1
for k, v in sorted(other.items(), key=lambda x: -x[1])[:8]:
    print('  %6d  %s' % (v, k.decode(errors='replace')))
# hour-by-hour rate of timeouts
to = [float(m.group(1)) for m in re.finditer(rb'\[(\d{10}\.\d+)\] \[frontier_info_structure\]: ESDF service', data)]
hrs = {}
for x in to: hrs[int((x - t[0]) // 3600)] = hrs.get(int((x - t[0]) // 3600), 0) + 1
print('  timeouts per hour: ' + ' '.join(str(hrs.get(h, 0)) for h in range(int(tot // 3600) + 1)))
