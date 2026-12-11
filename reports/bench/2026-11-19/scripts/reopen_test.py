#!/usr/bin/env python3
"""reopen_test.py <cycles> [drones]: stop and start tab 2 (PX4 agent + vision bridge) repeatedly,
time how long PX4 data takes to come back, and list new kernel messages about the adapters."""
import os, sys, threading, time
os.environ.setdefault('FLEET_IP_buckshee', '192.168.0.125')
sys.path.insert(0, '/home/ssg/multi-robot-coordination/console')
import fleet_console as fc
N = int(sys.argv[1]); drones = sys.argv[2:] or list(fc.FLEET)
opts = dict(planner='simple', debug=False, profile='figures')
KERN = ("journalctl -k -b --no-pager --since '%s' 2>/dev/null | grep -aiE 'cp210x|ttyUSB|urb stopped|usb 1-2' | "
        "grep -avE 'converter (detected|now attached)' | tail -8")
lock = threading.Lock()
def say(m):
    with lock: print(time.strftime('%H:%M:%S ') + m, flush=True)
res = {d: [] for d in drones}
def work(d):
    link = fc.Link(d, lambda m: None); link.start()
    since = fc.ssh(d, "date '+%F %T'")[1].strip()
    def px():
        st = link.status()
        return fc.g(st, 'ros', 'px4', 'hz', default=0) or 0, bool(fc.g(st, 'ros', 'px4', 'xy_valid'))
    t0 = time.monotonic()
    while px()[0] < 50 and time.monotonic() - t0 < 40: time.sleep(0.5)
    say('%s: before the test %d Hz' % (d, px()[0]))
    for i in range(1, N + 1):
        fc.stop_tab(d, 2)
        t = time.monotonic()
        while px()[0] > 5 and time.monotonic() - t < 20: time.sleep(0.3)      # the probe must see it go
        t_start = time.monotonic()
        fc.start_tab(d, 2, drones, opts)
        t_data = t_valid = None
        while time.monotonic() - t_start < 90:
            hz, xy = px()
            if t_data is None and hz >= 50: t_data = time.monotonic() - t_start
            if t_data is not None and xy: t_valid = time.monotonic() - t_start; break
            time.sleep(0.3)
        res[d].append((t_data, t_valid))
        say('%s: reopen %d/%d  PX4 data after %s  position valid after %s' % (
            d, i, N, '%.0f s' % t_data if t_data else 'NEVER (90 s)', '%.0f s' % t_valid if t_valid else 'NEVER (90 s)'))
        time.sleep(4)
    k = fc.ssh(d, KERN % since)[1].strip()
    n_agent = fc.ssh(d, "docker exec %s pgrep -c -x MicroXRCEAgent" % fc.CONTAINER)[1].strip()
    say('%s: agents running %s; kernel messages about the adapters during the test: %s' % (d, n_agent, k or 'none'))
    link.stop()
ts = [threading.Thread(target=work, args=(d,)) for d in drones]
[t.start() for t in ts]; [t.join() for t in ts]
for d in drones:
    ok = [r for r in res[d] if r[0] and r[1]]
    print('%-14s %d/%d reopens recovered; data after %s s, valid after %s s' % (
        d, len(ok), N, '/'.join('%.0f' % r[0] if r[0] else '-' for r in res[d]), '/'.join('%.0f' % r[1] if r[1] else '-' for r in res[d])))
