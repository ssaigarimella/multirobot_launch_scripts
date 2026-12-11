#!/usr/bin/env python3
"""runprobe.py <script> <args...> [-- drones]: run a python script inside each drone's container, in parallel."""
import os, sys, threading, shlex
os.environ.setdefault('FLEET_IP_buckshee', '192.168.0.125')
sys.path.insert(0, '/home/ssg/multi-robot-coordination/console')
import fleet_console as fc
a = sys.argv[1:]
drones = list(fc.FLEET)
if '--' in a:
    i = a.index('--'); drones = a[i + 1:]; a = a[:i]
src = open(a[0]).read(); args = ' '.join(shlex.quote(x) for x in a[1:])
tmo = int(os.environ.get('FAN_TIMEOUT', '120'))
out = {}
def run(d):
    vid = fc.FLEET[d][0]
    inner = ('source /opt/ros/humble/setup.bash && source /workspaces/isaac_ros-dev/install/setup.bash && '
             'export ROS_DOMAIN_ID=%d ROS_LOCALHOST_ONLY=0 && { [ -f /tmp/fleet_probe_udp.xml ] && export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fleet_probe_udp.xml; true; } && python3 - %s' % (vid, args))
    cmd = "docker exec -i -u admin %s bash -c %s <<'PYEOF'\n%s\nPYEOF" % (fc.CONTAINER, shlex.quote(inner), src)
    out[d] = fc.ssh(d, cmd, timeout=tmo)
ts = [threading.Thread(target=run, args=(d,)) for d in drones]
[t.start() for t in ts]; [t.join() for t in ts]
for d in drones:
    print('===== %s =====' % d); print(out[d][1].rstrip())
