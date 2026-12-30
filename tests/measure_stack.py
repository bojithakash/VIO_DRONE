#!/usr/bin/env python3
"""CPU / RAM of the whole drone_1.5.2 stack. Samples every process by group once per second (psutil, % of ONE core, RSS) in two phases of the RUNNING simulation:
idle on the ground, then flying to a goal. Run through tests/measure_stack.sh (it starts the VIO bag replay on its own ROS domain)."""
import json, re, subprocess, sys, time
import psutil

GROUPS = [  # (group, label, regex on cmdline)
    ('VIO', 'OpenVINS (ov_msckf)', r'run_subscribe_msckf'),
    ('VIO', 'vio_guard', r'lib/vio_core/vio_guard'),
    ('VIO', 'vio static TFs / launch', r'static_transform_publisher|launch .*vio_replay'),
    ('VIO', 'bag player (stands in for the camera driver)', r'ros2 bag play|rosbag2'),
    ('AUTONOMY', 'mapping_node', r'mapping_node'),
    ('AUTONOMY', 'local_planner (MPPI)', r'local_planner_node'),
    ('AUTONOMY', 'planner2d (global A*)', r'planner2d_node'),
    ('AUTONOMY', 'perception (dynamic objects)', r'perception_node'),
    ('AUTONOMY', 'voa', r'voa_node'),
    ('AUTONOMY', 'front_camera_health', r'front_health_node'),
    ('AUTONOMY', 'vio_adapter', r'vio_adapter_node'),
    ('AUTONOMY', 'goal_relay', r'goal_relay_node'),
    ('AUTONOMY', 'frame_marker + robot_state_publisher', r'frame_marker_node|robot_state_publisher'),
    ('AUTONOMY', 'hflow_monitor', r'hflow_monitor_node'),
    ('AUTONOMY', 'nav launch process', r'launch drone152_bringup nav.launch'),
    ('SIM-ONLY', 'synthetic rig (fake camera/VIO/drone)', r'synthetic_rig\.py'),
    ('SIM-ONLY', 'RViz', r'rviz2'),
]


def mine(p):
    try:
        return p.environ().get('ROS_DOMAIN_ID') in ('87', '88')
    except psutil.Error:
        return False


def snapshot():
    out = {}
    for p in psutil.process_iter(['pid', 'cmdline']):
        try:
            c = ' '.join(p.info['cmdline'] or [])
            if 'measure_stack' in c:
                continue
            if not mine(p) and not re.search(r'rviz2 -d', c):
                continue
            for i, (_, _, rx) in enumerate(GROUPS):
                if re.search(rx, c):
                    out.setdefault(i, []).append(p); break
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass
    return out


def run_phase(name, seconds, state):
    samples = {i: [] for i in range(len(GROUPS))}; sysc, sysm = [], []
    for p in [p for ps in snapshot().values() for p in ps]:
        try: p.cpu_percent(None)
        except psutil.Error: pass
    psutil.cpu_percent(None); t_end = time.time() + seconds
    while time.time() < t_end:
        time.sleep(1.0)
        procs = snapshot(); sysc.append(psutil.cpu_percent(None)); sysm.append(psutil.virtual_memory().used / 2**20)
        for i, ps in procs.items():
            c = r = 0.0
            for p in ps:
                try:
                    c += p.cpu_percent(None); r += p.memory_info().rss / 2**20
                except psutil.Error: pass
            samples[i].append((c, r))
    res = {'phase': name, 'seconds': seconds, 'sys_cpu_pct_of_machine': [round(x, 1) for x in sysc], 'sys_used_mib': [round(x) for x in sysm], 'groups': {}}
    for i, s in samples.items():
        if not s: continue
        cpu = sorted(x[0] for x in s)
        res['groups'][i] = {'group': GROUPS[i][0], 'label': GROUPS[i][1], 'cpu_avg': round(sum(cpu) / len(cpu), 1), 'cpu_p95': round(cpu[int(0.95 * (len(cpu) - 1))], 1), 'cpu_max': round(cpu[-1], 1),
                            'rss_avg_mib': round(sum(x[1] for x in s) / len(s), 1), 'rss_max_mib': round(max(x[1] for x in s), 1), 'n': len(s)}
    return res


if __name__ == '__main__':
    idle_s, fly_s, goal, out = float(sys.argv[1]), float(sys.argv[2]), sys.argv[3], sys.argv[4]
    results = [run_phase('idle (drone on the ground)', idle_s, 'idle')]
    subprocess.run(['bash', '-c', 'ROS_DOMAIN_ID=88 ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: %s, y: %s, z: 0.0}, orientation: {w: 1.0}}}" >/dev/null 2>&1' % tuple(goal.split(','))])
    results.append(run_phase('flying (takeoff + flight to goal, then hold)', fly_s, 'fly'))
    json.dump({'results': results, 'cpus': psutil.cpu_count(), 'ram_total_mib': round(psutil.virtual_memory().total / 2**20)}, open(out, 'w'), indent=1)
    print('measure done ->', out)
