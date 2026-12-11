#!/usr/bin/env python3
"""thermal_sampler.py - 1 Hz log of the onboard computer's temperatures,
clocks, throttle state and rail power. Runs ON the drone, host side.

Read-only and standard library only: every value comes from sysfs/procfs, so
it needs no sudo and changes nothing on the vehicle. Started by
thermal_bench.sh; the phase label of each row is whatever the one-line file
given as the second argument holds at that second.

    python3 thermal_sampler.py <out.csv> <phase_file>

Columns
    t_unix, phase, pmode            pmode = nvpmodel's status file (0 = MAXN)
    tj_c .. cv2_c                   the nine thermal zones [deg C]
    fan_pwm, fan_rpm
    thr_cpu0, thr_cpu4, thr_gpu     state of the three passive cooling devices
                                    (0 = not throttling; they engage at 99 C)
    alert                           highest state of the *-throttle-alert devices
    cpu_online                      cores online
    f_cpu0_khz, f_cpu4_khz          clock of each CPU cluster right now
    fmax_cpu0_khz, fmax_cpu4_khz    clock ceiling (the power mode or the
                                    thermal governor lowers it)
    f_gpu_hz, fmax_gpu_hz, gpu_load_pct
    p_in_mw, p_cpu_gpu_cv_mw, p_soc_mw   module input and the two core rails
    cpu_busy_pct, mem_avail_mb
"""
import glob
import os
import sys
import time

out, phase_file = sys.argv[1], sys.argv[2]


def rd(p, default=''):
    try:
        with open(p) as f:
            return f.read().strip()
    except OSError:
        return default


def num(p, scale=1.0, fmt='%.1f'):
    v = rd(p)
    try:
        return fmt % (float(v) * scale)
    except ValueError:
        return ''


ZONES = ['tj', 'cpu', 'gpu', 'soc0', 'soc1', 'soc2', 'cv0', 'cv1', 'cv2']
zone = {}
for z in glob.glob('/sys/devices/virtual/thermal/thermal_zone*'):
    zone[rd(z + '/type').replace('-thermal', '')] = z + '/temp'
cool = {}
for c in glob.glob('/sys/class/thermal/cooling_device*'):
    cool[rd(c + '/type')] = c + '/cur_state'
RAILS = ['VDD_IN', 'VDD_CPU_GPU_CV', 'VDD_SOC']
rail = {}
for h in glob.glob('/sys/class/hwmon/hwmon*'):
    if rd(h + '/name').startswith('ina3221'):
        for i in range(1, 5):
            lab = rd('%s/in%d_label' % (h, i))
            if lab:
                rail[lab] = ('%s/in%d_input' % (h, i), '%s/curr%d_input' % (h, i))
fan_pwm = (glob.glob('/sys/devices/platform/pwm-fan/hwmon/hwmon*/pwm1') or [''])[0]
fan_rpm = (glob.glob('/sys/class/hwmon/hwmon*/rpm') or [''])[0]
gpu = (glob.glob('/sys/class/devfreq/17000000.gpu') or glob.glob('/sys/class/devfreq/*gpu*') or [''])[0]
gpu_load = next((p for p in ('/sys/devices/platform/gpu.0/load', '/sys/devices/gpu.0/load',
                             '/sys/devices/platform/17000000.gpu/load') if os.path.exists(p)), '')
POL = '/sys/devices/system/cpu/cpufreq/policy%d/%s'


def cpu_times():
    v = rd('/proc/stat').splitlines()[0].split()[1:9]
    v = [int(x) for x in v]
    return sum(v), v[3] + v[4]


def power(name):
    if name not in rail:
        return ''
    try:
        return '%.0f' % (float(rd(rail[name][0])) * float(rd(rail[name][1])) / 1000.0)
    except ValueError:
        return ''


def online():
    n = 0
    for part in rd('/sys/devices/system/cpu/online').split(','):
        if '-' in part:
            a, b = part.split('-')
            n += int(b) - int(a) + 1
        elif part:
            n += 1
    return n


cols = (['t_unix', 'phase', 'pmode'] + [z + '_c' for z in ZONES] +
        ['fan_pwm', 'fan_rpm', 'thr_cpu0', 'thr_cpu4', 'thr_gpu', 'alert', 'cpu_online',
         'f_cpu0_khz', 'f_cpu4_khz', 'fmax_cpu0_khz', 'fmax_cpu4_khz',
         'f_gpu_hz', 'fmax_gpu_hz', 'gpu_load_pct',
         'p_in_mw', 'p_cpu_gpu_cv_mw', 'p_soc_mw', 'cpu_busy_pct', 'mem_avail_mb'])
new = not os.path.exists(out) or os.path.getsize(out) == 0
f = open(out, 'a', buffering=1)
if new:
    f.write(','.join(cols) + '\n')
print('thermal sampler -> %s' % out, flush=True)

tot0, idle0 = cpu_times()
t_next = time.time()
while True:
    t_next += 1.0
    time.sleep(max(0.0, t_next - time.time()))
    tot1, idle1 = cpu_times()
    busy = 100.0 * (1.0 - (idle1 - idle0) / max(1, tot1 - tot0))
    tot0, idle0 = tot1, idle1
    mem = ''
    for line in rd('/proc/meminfo').splitlines():
        if line.startswith('MemAvailable'):
            mem = str(int(line.split()[1]) // 1024)
    alerts = [int(rd(p, '0') or 0) for k, p in cool.items() if k.endswith('throttle-alert')]
    row = ['%.3f' % time.time(), rd(phase_file, 'none') or 'none',
           rd('/var/lib/nvpmodel/status').replace('pmode:', '')]
    row += [num(zone.get(z, ''), 0.001, '%.2f') for z in ZONES]
    row += [rd(fan_pwm), rd(fan_rpm),
            rd(cool.get('cpufreq-cpu0', '')), rd(cool.get('cpufreq-cpu4', '')),
            rd(cool.get('devfreq-17000000.gpu', '')), str(max(alerts) if alerts else ''),
            str(online()),
            rd(POL % (0, 'scaling_cur_freq')), rd(POL % (4, 'scaling_cur_freq')),
            rd(POL % (0, 'scaling_max_freq')), rd(POL % (4, 'scaling_max_freq')),
            rd(gpu + '/cur_freq'), rd(gpu + '/max_freq'), num(gpu_load, 0.1, '%.1f'),
            power('VDD_IN'), power('VDD_CPU_GPU_CV'), power('VDD_SOC'),
            '%.1f' % busy, mem]
    f.write(','.join(row) + '\n')
