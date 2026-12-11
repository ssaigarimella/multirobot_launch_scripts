#!/usr/bin/env python3
"""fan.py <drones|all> -- <remote command>   run one command on several drones in parallel"""
import os, sys, threading
os.environ.setdefault('FLEET_IP_buckshee', '192.168.0.125')
sys.path.insert(0, '/home/ssg/multi-robot-coordination/console')
import fleet_console as fc
a = sys.argv[1:]
i = a.index('--')
drones = a[:i]
if drones == ['all']:
    drones = ['delta', 'buckshee', 'ghost', 'thunderstrike']
cmd = ' '.join(a[i + 1:])
tmo = int(os.environ.get('FAN_TIMEOUT', '60'))
out = {}
def run(d):
    try:
        out[d] = fc.ssh(d, cmd, timeout=tmo)
    except Exception as e:
        out[d] = 'EXC %r' % (e,)
ts = [threading.Thread(target=run, args=(d,)) for d in drones]
[t.start() for t in ts]; [t.join() for t in ts]
for d in drones:
    r = out[d]
    if isinstance(r, tuple):
        r = ('' if r[0] == 0 else '[exit %s] ' % r[0]) + r[1]
    print('===== %s =====' % d)
    print(str(r).rstrip())
