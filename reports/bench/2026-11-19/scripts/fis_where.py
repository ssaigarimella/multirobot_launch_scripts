import glob, os, re, time, bisect
L = '/mnt/nova_ssd/workspaces/isaac_ros-dev/experiment_logs'
def newest_big(pat):
    fs = sorted(glob.glob(L + '/' + pat), key=os.path.getmtime)
    return [f for f in fs if os.path.getsize(f) > 300000][-3:]
# today's first session logs (before the tab restarts): pick the tab1/tab3 pair that started around 14:59
t3 = [f for f in glob.glob(L + '/pane_fleet_tab3_*.log') if abs(int(re.search(r'tab3_(\d+)', f).group(1)) - 1795118385) < 60][0]
t1 = [f for f in glob.glob(L + '/pane_fleet_tab1_*.log') if abs(int(re.search(r'tab1_(\d+)', f).group(1)) - 1795118358) < 60][0]
d3 = open(t3, 'rb').read(); d1 = open(t1, 'rb').read()
fis = [float(m.group(1)) for m in re.finditer(rb'\[(\d{10}\.\d+)\] \[frontier_info_structure\]: FIS: ', d3)]
to = [float(m.group(1)) for m in re.finditer(rb'\[(\d{10}\.\d+)\] \[frontier_info_structure\]: ESDF service', d3)]
wr = [float(m.group(1)) for m in re.finditer(rb'\[(\d{10}\.\d+)\] \[nvblox_node\]: Successfully wrote requested ESDF', d1)]
a, b = max(fis[0], wr[0]), min(fis[-1], wr[-1])
fis = [x for x in fis if a <= x <= b]; wr = [x for x in wr if a <= x <= b]; to = [x for x in to if a <= x <= b]
print('%s: %.0f min; mapper wrote %d answers, frontier finder used %d, timeouts %d' % (os.uname().nodename, (b - a) / 60, len(wr), len(fis), len(to)))
# answers written with no frontier update within 2.5 s after
lost = [w for w in wr if not any(0 <= f - w <= 2.5 for f in fis[bisect.bisect_left(fis, w):bisect.bisect_left(fis, w) + 2])]
print('answers the mapper wrote that the frontier finder never used: %d' % len(lost))
# for each timeout (request sent 10 s before): did the mapper write an answer in that 10 s?
for t in to[:12]:
    inwin = [w for w in wr if t - 10.2 <= w <= t]
    lastf = max([f for f in fis if f < t - 9.5] or [0])
    print('  timeout at %s: request sent ~%s; mapper answers written in those 10 s: %d %s' % (
        time.strftime('%H:%M:%S', time.localtime(t)), time.strftime('%H:%M:%S', time.localtime(t - 10)), len(inwin),
        ['+%.1fs' % (w - (t - 10)) for w in inwin]))
lat = []
for f in fis:
    i = bisect.bisect_right(wr, f) - 1
    if i >= 0 and f - wr[i] < 3: lat.append(f - wr[i])
lat.sort()
if lat: print('answer written -> frontier update logged: median %.2f s, 90%% %.2f s, max %.2f s' % (lat[len(lat) // 2], lat[int(0.9 * len(lat))], lat[-1]))
