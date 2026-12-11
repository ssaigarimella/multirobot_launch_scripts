import csv, glob, os, sys, time, subprocess
L = '/mnt/nova_ssd/workspaces/isaac_ros-dev/experiment_logs'
T0 = float(sys.argv[1]); T1 = float(sys.argv[2]) if len(sys.argv) > 2 else time.time()
def rows(prefix):
    fs = sorted(glob.glob(os.path.join(L, prefix + '_2026*.csv')), key=os.path.getmtime)
    if not fs: return []
    out = []
    for line in csv.DictReader(l.replace('\0', '') for l in open(fs[-1], errors='replace')):
        try: t = float(line.get('t') or line.get('t_unix'))
        except (TypeError, ValueError): continue
        if T0 <= t <= T1: out.append(line)
    return out
def f(x, d=float('nan')):
    try: return float(x)
    except (TypeError, ValueError): return d
dur = T1 - T0
print('window %.0f s' % dur)
# LoRa
rx = rows('lora_rx'); per = {}
for r in rx:
    if r['kind'] == 'pose': per.setdefault(r['peer'], []).append((f(r['t']), f(r['rssi']), f(r['snr'])))
for p in sorted(per):
    v = per[p]; ts = [a[0] for a in v]; gaps = [b - a for a, b in zip(ts, ts[1:])] or [0]
    print('LoRa from %s: %.2f pose/s, longest gap %.2f s, RSSI %.0f dBm, SNR %.1f dB' % (p, len(v) / dur, max(gaps), sum(a[1] for a in v) / len(v), sum(a[2] for a in v) / len(v)))
lk = rows('link'); pl = {}
for r in lk: pl.setdefault(r['peer'], []).append(f(r['delivery']))
print('LoRa delivery (cumulative, min/last): ' + '  '.join('%s %.3f/%.3f' % (p, min(v), v[-1]) for p, v in sorted(pl.items())))
# keyframes
kf = rows('keyframes'); pk = {}
for r in kf: pk.setdefault(r['vehicle'], [0, 0]); pk[r['vehicle']][0] += f(r['frames'], 0); pk[r['vehicle']][1] += f(r['bytes'], 0)
print('keyframes: ' + '  '.join('veh %s %.2f/s %.0f kB/s' % (p, v[0] / dur, v[1] / dur / 1e3) for p, v in sorted(pk.items())))
# vio health
vh = rows('vio_health'); ticks = [r for r in vh if r['event'] == 'tick']
print('vio_health: %d ticks, vio_hz min %.0f, max jump %.3f m, reset_counter %s..%s, xy invalid ticks %d, lpos_invalid ticks %d, other events %s' % (
    len(ticks), min([f(r['vio_hz']) for r in ticks] or [0]), max([f(r['max_jump_m'], 0) for r in ticks] or [0]),
    ticks[0]['reset_counter'] if ticks else '-', ticks[-1]['reset_counter'] if ticks else '-',
    sum(1 for r in ticks if r['xy_valid'] != '1'), sum(1 for r in ticks if r['lpos_invalid'] not in ('0', '')),
    sorted(set(r['event'] for r in vh if r['event'] != 'tick')) or 'none'))
# system
sy = rows('sys_' + os.uname().nodename)
if sy:
    print('system: cpu busy mean %.0f%% max %.0f%%, mem avail min %.0f MB, temp max %.1f C, loop_dt max %.2f s, serial adapters seen %s' % (
        sum(f(r['cpu_busy_pct']) for r in sy) / len(sy), max(f(r['cpu_busy_pct']) for r in sy), min(f(r['mem_avail_mb']) for r in sy),
        max(f(r['temp_max_c']) for r in sy), max(f(r['loop_dt_s']) for r in sy), sorted(set(r['n_ttyusb'] + ':' + r['ttyusb'] for r in sy))))
ev = sorted(glob.glob(os.path.join(L, 'sys_events_*')), key=os.path.getmtime)
if ev:
    n = [l for l in open(ev[-1], errors='replace') if 'tty' in l.lower() or '/1-2.2' in l or '/1-2.3' in l]
    print('USB events on the serial adapters this session: %d %s' % (len(n), n[-2:] if n else ''))
k = subprocess.run("journalctl -k -b --no-pager 2>/dev/null | grep -aiE 'cp210x|ttyUSB|urb stopped|usb 1-2' | grep -avE 'converter (detected|now attached)|new full-speed|registered new|USB Serial support'", shell=True, capture_output=True, text=True).stdout.strip()
print('kernel messages about the adapters since boot: ' + (k[-600:] if k else 'none'))
