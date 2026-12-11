import glob, os, re, subprocess, sys, time
L = '/mnt/nova_ssd/workspaces/isaac_ros-dev/experiment_logs'
fs = sorted(glob.glob(L + '/pane_fleet_tab3_*.log'), key=os.path.getmtime)
pat = re.compile(rb'\[(\d{10}\.\d+)\] \[frontier_info_structure\]: (FIS: (\d+) clusters.*?, ([\d.]+) ms|ESDF service .* did not answer)')
for f in fs[-4:]:
    data = open(f, 'rb').read()
    t_fis = []; t_to = []; ms = []
    for m in pat.finditer(data):
        t = float(m.group(1))
        if m.group(2).startswith(b'FIS'):
            t_fis.append(t); ms.append(float(m.group(4)))
        else:
            t_to.append(t)
    if len(t_fis) < 5: continue
    g = sorted(b - a for a, b in zip(t_fis, t_fis[1:]))
    dur = t_fis[-1] - t_fis[0]
    print('%s  %s  %.0f min: %d updates, interval median %.1f s, 90%% %.1f s, max %.1f s; compute median %.0f ms; no-answer-in-10-s warnings %d (%.1f per 10 min)' % (
        os.path.basename(f), time.strftime('%m-%d %H:%M', time.localtime(t_fis[0])), dur / 60, len(t_fis), g[len(g) // 2], g[int(0.9 * len(g))], g[-1],
        sorted(ms)[len(ms) // 2], len(t_to), len(t_to) / max(dur, 1) * 600))
