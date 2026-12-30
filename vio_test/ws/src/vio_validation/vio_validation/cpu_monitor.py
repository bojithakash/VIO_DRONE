"""TEST 8: per-process CPU (% of ONE core and % of whole machine), RSS, CPU temperature and frequency.
ros2 run vio_validation cpu_monitor --duration 60 [--csv out.csv]
Target: total VIO stack <= 20-30 % of the machine (all cores)."""
import argparse
import glob
import os
import subprocess
import time

PAT = ['realsense2_camera_node', 'run_subscribe_msckf', 'vio_guard', 'vio_mapper', 'rviz2']
TICK = os.sysconf('SC_CLK_TCK')
NCPU = os.cpu_count()


def pids():
    out = {}
    for p in filter(str.isdigit, os.listdir('/proc')):
        try:
            c = open(f'/proc/{p}/cmdline').read()
        except OSError:
            continue
        for n in PAT:
            if n in c and 'cpu_monitor' not in c:
                out[int(p)] = n
    return out


def cpu_ticks(p):
    try:
        f = open(f'/proc/{p}/stat').read().rsplit(')', 1)[1].split()
        return int(f[11]) + int(f[12])
    except OSError:
        return None


def rss_mb(p):
    try:
        for l in open(f'/proc/{p}/status'):
            if l.startswith('VmRSS'):
                return int(l.split()[1]) / 1024
    except OSError:
        pass
    return 0.0


def temps():
    t = []
    for z in glob.glob('/sys/class/thermal/thermal_zone*/temp'):
        try:
            t.append(int(open(z).read()) / 1000)
        except OSError:
            pass
    return max(t) if t else float('nan')


def freq():
    f = []
    for z in glob.glob('/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq'):
        try:
            f.append(int(open(z).read()) / 1000)
        except OSError:
            pass
    return (sum(f) / len(f)) if f else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=60)
    ap.add_argument('--interval', type=float, default=2.0)
    ap.add_argument('--csv')
    a = ap.parse_args()
    prev = {p: cpu_ticks(p) for p in pids()}
    names = pids()
    t0 = time.time()
    tot_samples = []
    rows = []
    while time.time() - t0 < a.duration:
        time.sleep(a.interval)
        cur = {p: cpu_ticks(p) for p in pids()}
        names = pids()
        per = {}
        mem = 0.0
        for p, c in cur.items():
            if c is not None and prev.get(p) is not None:
                per[names[p]] = per.get(names[p], 0) + (c - prev[p]) / TICK / a.interval * 100
            mem += rss_mb(p)
        prev = cur
        core = sum(per.values())
        machine = core / NCPU
        tot_samples.append(machine)
        print(f'{time.time()-t0:5.0f}s  ' + '  '.join(f'{k}={v:5.1f}%' for k, v in sorted(per.items())) +
              f'  | stack={core:5.1f}% of 1 core = {machine:4.1f}% of {NCPU} cores  RSS={mem:6.0f} MB  T={temps():.0f}C  f={freq():.0f}MHz')
        rows.append((time.time() - t0, core, machine, mem, temps(), freq()))
    if tot_samples:
        print(f'MEAN stack CPU = {sum(tot_samples)/len(tot_samples):.1f}% of the machine, peak {max(tot_samples):.1f}%')
    if a.csv:
        open(a.csv, 'w').write('t,core_pct,machine_pct,rss_mb,temp_c,freq_mhz\n' + '\n'.join(','.join(f'{x:.2f}' for x in r) for r in rows))


if __name__ == '__main__':
    main()
