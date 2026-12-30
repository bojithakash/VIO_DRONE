#!/usr/bin/env python3
"""SIMULATION ONLY. Generates the world 'busy_warehouse': 30 x 18 m hall, 4 zones, 16 moving obstacles.   python3 sitl/make_dynamic_world.py
Writes simulation/worlds/busy_warehouse.sdf (+ empty glass list) and run/busy_warehouse_plan.png, then checks offline (no Gazebo):
  1. no moving obstacle touches a wall / rack / pillar, or comes near the take-off pad      2. a drone of the planner's collision radius and speed can
  fly from the pad to the finish between the moving obstacles, for many start times (search in x, y, time). Not written if a check fails.
People, carts and flying balls are Gazebo actors: the cameras see them, but they have NO collision (the drone would pass through). Walls, racks, pillars
and the rotating gates are solid. World helpers follow vio_drone_three/scripts/generate_worlds.py."""
import heapq
import itertools
import math
import os
import sys

import numpy as np
import yaml

S = os.path.dirname(os.path.abspath(__file__))
NAME = 'busy_warehouse'
LIGHT = yaml.safe_load(open(os.path.join(S, 'config', 'simulation.yaml')))['lighting']
X0, X1, Y0, Y1, H, T = -15.0, 15.0, -9.0, 9.0, 3.5, 0.2
SPAWN = (-13.5, 0.0)
FINISH = (13.6, 0.0)
R_DRONE, V_DRONE = 0.40, 0.8                    # config/navigation.yaml: collision radius 0.36 + 0.02 + 0.02, governor v_max
ids = itertools.count()
parts, solids, movers, gates = [], [], [], []   # XML; (cx, cy, half_x, half_y) or (cx, cy, r) at flight height; (name, period, samples, radius)


# ------------------------------------------------------------------ static parts
def mat(tex=None, rgba=(0.8, 0.8, 0.8, 1)):
    if tex:
        return ('<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>model://d3_textures/textures/%s.png</albedo_map>'
                '<roughness>0.9</roughness><metalness>0</metalness></metal></pbr></material>' % tex)
    c = ' '.join('%g' % v for v in rgba)
    return '<material><ambient>%s</ambient><diffuse>%s</diffuse><specular>0.1 0.1 0.1 1</specular></material>' % (c, c)


def static(name, pos, geom, m, collide=True):
    col = '<collision name="c"><geometry>%s</geometry></collision>' % geom if collide else ''
    parts.append('<model name="%s_%d"><static>true</static><pose>%.3f %.3f %.3f 0 0 0</pose><link name="l">%s<visual name="v"><geometry>%s</geometry>%s</visual></link></model>'
                 % (name, next(ids), *pos, col, geom, m))


def box(name, pos, size, tex=None, rgba=(0.8, 0.8, 0.8, 1), collide=True):
    static(name, pos, '<box><size>%.3f %.3f %.3f</size></box>' % tuple(size), mat(tex, rgba), collide)
    if collide and pos[2] - size[2] / 2 < 1.4 and pos[2] + size[2] / 2 > 0.6:
        solids.append((pos[0], pos[1], size[0] / 2, size[1] / 2))


def pillar(x, y, r, tex='brick'):
    static('pillar', (x, y, H / 2), '<cylinder><radius>%.3f</radius><length>%.3f</length></cylinder>' % (r, H), mat(tex))
    solids.append((x, y, r))


def wall_y(x, tex, doors):
    """Wall across the hall at x; doors = (y0, y1), 2.3 m high."""
    cur = Y0
    for a, b in sorted(doors) + [(Y1, Y1)]:
        box('wall', (x, (cur + a) / 2, H / 2), (T, a - cur, H), tex)
        if b > a:
            box('lintel', (x, (a + b) / 2, (2.3 + H) / 2), (T, b - a, H - 2.3), tex)
        cur = b


def rack(x, y, length, depth=0.5, h=2.4):
    """Storage rack along y: closed back panel + shelves with boxes (texture for the VIO)."""
    box('rack', (x, y, h / 2), (0.06, length, h), 'wood')
    for z in (0.05, 0.85, 1.65, h):
        box('shelf', (x, y, z), (depth, length, 0.05), 'wood')
    rng = np.random.default_rng(int(abs(x * 10 + y * 100)))
    for k in range(int(length / 0.9)):
        for z in (0.1, 0.9, 1.7):
            s = rng.uniform(0.3, 0.6)
            box('goods', (x, y - length / 2 + 0.5 + 0.9 * k, z + s / 2), (depth * 0.9, rng.uniform(0.45, 0.75), s), ('fabric', 'dots', 'concrete')[int(rng.integers(3))])


# ------------------------------------------------------------------ moving parts
def path(points, speed, loop, pause, corner=0.5, dt=0.25):
    """Time samples (t, x, y, yaw). Loop: rounded corners at constant speed. Shuttle: there and back, pausing at the ends.
    Dense samples, because Gazebo joins waypoints with a spline that would swing wide at far-apart corner points."""
    p = [np.array(q, float) for q in points]
    if loop:
        dense = []
        for a, b, c in zip(p[-1:] + p[:-1], p, p[1:] + p[:1]):
            s, e = b + corner * (a - b) / np.linalg.norm(a - b), b + corner * (c - b) / np.linalg.norm(c - b)
            dense += [(1 - u) ** 2 * s + 2 * u * (1 - u) * b + u * u * e for u in np.linspace(0, 1, 9)]
        dense.append(dense[0]); d = np.array(dense)
        L = np.r_[0, np.cumsum(np.linalg.norm(np.diff(d, axis=0), axis=1))]
        n = int(math.ceil(L[-1] / speed / dt)); s = np.linspace(0, L[-1], n + 1); t = s / speed
        xy = np.c_[np.interp(s, L, d[:, 0]), np.interp(s, L, d[:, 1])]
        g = np.roll(xy[:-1], -1, axis=0) - xy[:-1]; yaw = np.unwrap(np.arctan2(g[:, 1], g[:, 0])); yaw = np.r_[yaw, yaw[0] + round((yaw[-1] - yaw[0]) / (2 * math.pi)) * 2 * math.pi]
        return np.c_[t, xy, yaw]
    a, b = p; D = np.linalg.norm(b - a); T1 = D / speed + 0.8; yaw = math.atan2(*(b - a)[::-1])           # 0.8 s: soft start and stop
    out = []
    for t in np.r_[np.arange(0, 2 * (T1 + pause), dt), 2 * (T1 + pause)]:
        q = min(t, T1) if t <= T1 + pause else T1 - min(t - T1 - pause, T1)
        ac = speed / 0.8; s = 0.5 * ac * q * q if q < 0.8 else (D - 0.5 * ac * (T1 - q) ** 2 if q > T1 - 0.8 else speed * (q - 0.4))
        out.append((t, *(a + (b - a) * s / D), yaw))
    return np.array(out)


def actor(name, points, speed, z, radius, visuals, loop=True, pause=1.0, start=0.0):
    """start = fraction of the cycle where it begins, so that objects are out of step."""
    w = path(points, speed, loop, pause); n = len(w) - 1; k = int(start * n)
    r = np.r_[w[k:n], w[:k + 1]]; period = w[-1, 0]; r[:, 0] = np.r_[w[k:n, 0] - w[k, 0], w[:k + 1, 0] + period - w[k, 0]]; r[:, 3] = np.unwrap(r[:, 3])
    wp = ''.join('<waypoint><time>%.3f</time><pose>%.3f %.3f %.3f 0 0 %.4f</pose></waypoint>' % (t, x, y, z, a) for t, x, y, a in r)
    parts.append('<actor name="%s"><link name="body">%s</link><script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>'
                 '<trajectory id="0" type="move">%s</trajectory></script></actor>' % (name, visuals, wp))
    movers.append((name, period, r, radius))


def vis(name, geom, rgba, z=0.0):
    return '<visual name="%s"><pose>0 0 %g 0 0 0</pose><geometry>%s</geometry>%s</visual>' % (name, z, geom, mat(rgba=rgba))


def person(name, points, speed, rgba, **kw):
    actor(name, points, speed, 0.875, 0.25, vis('torso', '<cylinder><radius>0.25</radius><length>1.5</length></cylinder>', rgba)
          + vis('head', '<sphere><radius>0.12</radius></sphere>', (0.9, 0.75, 0.6, 1), 0.8), **kw)


def cart(name, points, speed, **kw):
    actor(name, points, speed, 0.8, 0.50, vis('body', '<box><size>0.8 0.6 1.3</size></box>', (0.85, 0.65, 0.1, 1)) + vis('mast', '<box><size>0.12 0.5 0.6</size></box>', (0.15, 0.15, 0.15, 1), 0.95), loop=False, **kw)


def ball(name, points, speed, **kw):
    actor(name, points, speed, 1.1, 0.28, vis('ball', '<sphere><radius>0.28</radius></sphere>', (0.2, 0.35, 0.85, 1)), loop=False, **kw)


def gate(name, x, y, half, omega):
    """Rotating gate: solid paddle 0.5 m high around the flight height, on a post."""
    parts.append(f'<model name="{name}"><pose>{x} {y} 1.05 0 0 0</pose><link name="post"><inertial><mass>5</mass></inertial>'
                 f'<collision name="c"><geometry><cylinder><radius>0.06</radius><length>2.1</length></cylinder></geometry></collision>'
                 f'<visual name="v"><geometry><cylinder><radius>0.06</radius><length>2.1</length></cylinder></geometry>{mat(rgba=(0.2, 0.2, 0.2, 1))}</visual></link>'
                 f'<link name="bar"><gravity>false</gravity><inertial><mass>1</mass><inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.5</izz></inertia></inertial>'
                 f'<collision name="c"><geometry><box><size>{2 * half} 0.1 0.5</size></box></geometry></collision>'
                 f'<visual name="v"><geometry><box><size>{2 * half} 0.1 0.5</size></box></geometry>{mat(rgba=(0.9, 0.45, 0.1, 1))}</visual></link>'
                 f'<joint name="fix" type="fixed"><parent>world</parent><child>post</child></joint><joint name="spin" type="revolute"><parent>post</parent><child>bar</child>'
                 f'<axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'
                 f'<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController"><joint_name>spin</joint_name><initial_velocity>{omega}</initial_velocity></plugin></model>')
    gates.append((name, x, y, half + 0.05, omega))


def lamp(x, y, i):
    parts.append('<light name="lamp_%d" type="point"><pose>%g %g 3.2 0 0 0</pose><cast_shadows>false</cast_shadows><diffuse>1 1 1 1</diffuse><specular>0.1 0.1 0.1 1</specular>'
                 '<intensity>%g</intensity><attenuation><range>11</range><constant>0.4</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation></light>' % (next(ids), x, y, i * LIGHT['intensity_scale']))


# ------------------------------------------------------------------ the world
def build():
    parts.append('<model name="ground_plane"><static>true</static><link name="link"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision></link></model>')
    for i in range(15):
        for j in range(9):
            box('floor', (X0 + 1 + 2 * i, Y0 + 1 + 2 * j, -0.01), (2, 2, 0.02), 'floor_tile' if i % 7 < 4 else 'concrete', collide=False)
    for y, tex in ((Y0, 'brick'), (Y1, 'wall_dark')):
        for i in range(5):
            box('wall', (X0 + 3 + 6 * i, y, H / 2), (6, T, H), tex)
    wall_y(X0, 'wall', []); wall_y(X1, 'brick', [])
    box('roof', (0, 0, H + 0.05), (30.4, 18.4, 0.1), 'concrete')
    wall_y(-7.0, 'wall_dark', [(-5.5, -3.9), (3.5, 5.1)])
    wall_y(1.0, 'brick', [(-7.6, -6.0), (-0.8, 0.8)])
    wall_y(8.0, 'wall', [(-4.6, -3.0), (4.5, 6.1)])
    # zone A, entry hall: open, two walkers in front of the doors
    pillar(-10.0, 0.0, 0.2)
    box('crate', (-14.0, 7.8, 0.6), (1.4, 1.4, 1.2), 'wood'); box('crate', (-14.2, -7.9, 0.8), (1.0, 1.4, 1.6), 'wood'); box('crate', (-8.0, -8.2, 0.5), (1.2, 1.0, 1.0), 'fabric')
    person('worker_1', [(-11.6, -6.6), (-8.6, -6.6), (-8.6, -1.6), (-11.6, -1.6)], 0.8, (0.75, 0.2, 0.2, 1))
    person('worker_2', [(-11.6, 6.6), (-8.6, 6.6), (-8.6, 1.6), (-11.6, 1.6)], 0.9, (0.2, 0.55, 0.25, 1), start=0.4)
    # zone B, storage racks: a walker circles the middle rack, one patrols the exit aisle, a cart and a rotating gate at the ends
    rack(-4.6, 0.0, 5.2); rack(-1.7, 3.9, 5.0); rack(-1.7, -3.6, 4.4)
    person('worker_3', [(-6.0, -4.1), (-3.15, -4.1), (-3.15, 4.1), (-6.0, 4.1)], 0.8, (0.7, 0.45, 0.15, 1))
    person('worker_4', [(-0.2, -5.0), (-0.2, 5.0)], 0.9, (0.55, 0.25, 0.6, 1), loop=False, start=0.2)
    cart('cart_1', [(-6.1, -7.6), (-0.4, -7.6)], 0.7)
    gate('gate_1', -4.4, 6.7, 1.0, 0.6)
    # zone C, pillar forest: crossing traffic at two speeds, a flying ball at drone height, a cart
    for x, y, r in ((2.6, 3.0, 0.2), (2.6, -3.0, 0.2), (5.0, 0.3, 0.25), (5.0, 5.2, 0.15), (7.0, 2.4, 0.2), (5.0, -5.9, 0.2), (7.0, -1.3, 0.15)):
        pillar(x, y, r)
    person('worker_5', [(3.8, -6.6), (3.8, 6.4)], 1.0, (0.2, 0.3, 0.7, 1), loop=False, start=0.1)
    person('worker_6', [(6.1, 6.6), (6.1, -7.4)], 0.8, (0.8, 0.8, 0.2, 1), loop=False, start=0.5)
    ball('ball_1', [(1.9, -4.3), (7.2, -4.3)], 0.6, start=0.3)
    ball('ball_2', [(1.9, 1.5), (7.2, 1.5)], 0.7)
    cart('cart_2', [(2.0, 7.9), (7.0, 7.9)], 0.6, start=0.6)
    # zone D, chicane: 2 m gap in a barrier, two rotating gates, a cart before the south door, two walkers around the finish
    box('barrier', (11.2, -5.0, 0.9), (0.3, 7.8, 1.8), 'concrete'); box('barrier', (11.2, 5.0, 0.9), (0.3, 7.8, 1.8), 'concrete')
    gate('gate_2', 9.6, 2.1, 0.7, -0.8); gate('gate_3', 13.0, -2.6, 0.8, 0.7)
    cart('cart_3', [(9.6, -8.0), (9.6, -1.6)], 0.6, start=0.4)
    person('worker_7', [(12.2, 1.9), (14.2, 1.9), (14.2, 7.6), (12.2, 7.6)], 0.8, (0.75, 0.2, 0.45, 1))
    person('worker_8', [(12.2, -7.8), (14.2, -7.8), (14.2, -4.4), (12.2, -4.4)], 0.7, (0.15, 0.6, 0.6, 1), start=0.5)
    box('finish_panel', (14.88, 0.0, 1.5), (0.02, 1.6, 1.2), 'dots', collide=False)
    # light as in war_zone (12 lamps + weak sun), which suits the simulated cameras: they have no auto-exposure
    parts.append('<light name="sun" type="directional"><pose>0 0 50 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>%g</intensity><direction>0.3 0.4 -0.85</direction>'
                 '<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular></light>' % (0.5 * LIGHT['intensity_scale']))
    for x in (-11.0, -3.0, 4.5, 11.5):
        for y in (-6.0, 0.0, 6.0):
            lamp(x, y, 1.2)


# ------------------------------------------------------------------ offline checks
def dist_static(P):
    """Distance from points P (n x 2) to the nearest solid at flight height."""
    d = np.full(len(P), 1e9)
    for s in solids:
        if len(s) == 3: v = np.hypot(P[:, 0] - s[0], P[:, 1] - s[1]) - s[2]
        else:
            q = np.abs(P - np.array(s[:2])) - np.array(s[2:]); v = np.hypot(*np.maximum(q, 0).T) + np.minimum(q.max(axis=1), 0)
        d = np.minimum(d, v)
    return d


def dist_moving(P, t):
    d = np.full(len(P), 1e9)
    for _, period, r, rad in movers:
        u = t % period; d = np.minimum(d, np.hypot(P[:, 0] - np.interp(u, r[:, 0], r[:, 1]), P[:, 1] - np.interp(u, r[:, 0], r[:, 2])) - rad)
    for _, x, y, half, om in gates:
        c, s = math.cos(om * t), math.sin(om * t); a = np.clip((P[:, 0] - x) * c + (P[:, 1] - y) * s, -half, half)
        d = np.minimum(d, np.hypot(P[:, 0] - x - a * c, P[:, 1] - y - a * s) - 0.05)
    return d


def check_clearances():
    bad = []
    for name, _, r, rad in movers:
        c = dist_static(r[:, 1:3]).min() - rad; pad = np.hypot(r[:, 1] - SPAWN[0], r[:, 2] - SPAWN[1]).min() - rad
        print('  %-9s clearance to walls/racks %.2f m, to the take-off pad %.2f m, cycle %.0f s' % (name, c, pad, r[-1, 0]))
        if c < 0.1 or pad < 1.2: bad.append(name)
        for g, x, y, half, _ in gates:
            if np.hypot(r[:, 1] - x, r[:, 2] - y).min() - rad - half < 0.05: bad.append(name + ' hits ' + g)
    for g, x, y, half, _ in gates:
        c = dist_static(np.array([[x, y]]))[0] - half; print('  %-9s clearance %.2f m' % (g, c))
        if c < 0.1: bad.append(g)
    return bad


def fly(t0, margin, res=0.25):
    """Earliest arrival pad -> finish on a grid in (x, y, time), waiting allowed. Speed <= V_DRONE, clearance R_DRONE + margin from moving things. Seconds or None, + route."""
    xs, ys = np.arange(X0 + res, X1, res), np.arange(Y0 + res, Y1, res); nx, ny = len(xs), len(ys)
    P = np.stack(np.meshgrid(xs, ys, indexing='ij'), -1).reshape(-1, 2)
    free = (dist_static(P) >= R_DRONE).reshape(nx, ny); dt = res / V_DRONE; cache = {}
    def ok(k):
        if k not in cache:
            cache[k] = free & (np.minimum(dist_moving(P, t0 + k * dt), dist_moving(P, t0 + (k + 0.5) * dt)) >= R_DRONE + margin).reshape(nx, ny)
        return cache[k]
    cell = lambda q: (int(round((q[0] - xs[0]) / res)), int(round((q[1] - ys[0]) / res)))
    s, g = cell(SPAWN), cell(FINISH); heap = [(0, 0, s)]; came = {(0, s): None}
    while heap:
        _, k, c = heapq.heappop(heap)
        if c == g:
            route, n = [], (k, c)
            while n: route.append((n[0] * dt, xs[n[1][0]], ys[n[1][1]])); n = came[n]
            return k * dt, np.array(route[::-1])
        if k > 400: continue
        m = ok(k + 1)
        for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
            q = (c[0] + dx, c[1] + dy)
            if 0 <= q[0] < nx and 0 <= q[1] < ny and m[q] and (k + 1, q) not in came:
                came[(k + 1, q)] = (k, c); heapq.heappush(heap, (k + 1 + abs(q[0] - g[0]) + abs(q[1] - g[1]), k + 1, q))
    return None, None


def plan_png(route):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    f, ax = plt.subplots(figsize=(15, 9.5))
    for s in solids: ax.add_patch(Circle(s[:2], s[2], color='0.35') if len(s) == 3 else Rectangle((s[0] - s[2], s[1] - s[3]), 2 * s[2], 2 * s[3], color='0.35'))
    for i, (n, _, r, rad) in enumerate(movers):
        c = plt.cm.tab20(i); ax.plot(r[:, 1], r[:, 2], '--', color=c, lw=1.2); ax.add_patch(Circle(r[0, 1:3], rad, color=c)); ax.annotate(n, r[0, 1:3], xytext=(5, 7), textcoords='offset points', fontsize=8)
    for n, x, y, h, _ in gates: ax.add_patch(Circle((x, y), h, fill=False, ec='darkorange', lw=2)); ax.annotate(n, (x, y), ha='center', va='center', fontsize=8)
    if route is not None: ax.plot(route[:, 1], route[:, 2], color='tab:blue', lw=2.5, alpha=0.5, label='one possible route')
    ax.plot(*SPAWN, 'g^', ms=12, label='take-off'); ax.plot(*FINISH, 'r*', ms=16, label='finish'); ax.legend(loc='upper left', bbox_to_anchor=(0, -0.07), ncol=3)
    ax.set(xlim=(X0 - .3, X1 + .3), ylim=(Y0 - .3, Y1 + .3), aspect='equal', xlabel='world x [m]', ylabel='world y [m]', title='busy_warehouse')
    sx = ax.secondary_xaxis('top', functions=(lambda v: v - SPAWN[0], lambda v: v + SPAWN[0])); sx.set_xlabel('RViz map x [m]')
    os.makedirs(os.path.join(S, 'run'), exist_ok=True); p = os.path.join(S, 'run', NAME + '_plan.png'); f.savefig(p, dpi=90, bbox_inches='tight'); print('plan:', p)


if __name__ == '__main__':
    build(); print('%d parts, %d moving obstacles' % (len(parts), len(movers) + len(gates)))
    bad = check_clearances(); route = None
    for margin in (0.1, 0.3):
        res = [fly(t0, margin) for t0 in np.arange(0, 100, 10.0)]; T_ = [a for a, _ in res]
        print('  pad -> finish, %.1f m spare to moving things: %d of %d start times possible, %s s' % (margin, sum(a is not None for a in T_), len(T_), ['%.0f' % a if a else '-' for a in T_]))
        if margin == 0.1 and None in T_: bad.append('no route')
        route = res[0][1] if res[0][1] is not None else route
    plan_png(route)
    if bad: sys.exit('CHECK FAILED, world not written: ' + ', '.join(bad))
    amb = ' '.join('%.3f' % (v * LIGHT['ambient_scale']) for v in (0.20, 0.20, 0.20)) + ' 1'
    xml = ('<?xml version="1.0" encoding="UTF-8"?>\n<!-- GENERATED by sitl/make_dynamic_world.py - do not edit. -->\n<sdf version="1.9">\n  <world name="%s">\n'
           '    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate></physics>\n'
           '    <gravity>0 0 -9.8</gravity>\n    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>\n    <atmosphere type="adiabatic"/>\n'
           '    <scene><grid>false</grid><ambient>%s</ambient><background>0.55 0.6 0.65 1</background><shadows>true</shadows></scene>\n'
           '    <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>47.397971057728974</latitude_deg>'
           '<longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates>\n' % (NAME, amb)) + '\n'.join('    ' + p for p in parts) + '\n  </world>\n</sdf>\n'
    out = os.path.join(S, 'simulation', 'worlds', NAME + '.sdf'); open(out, 'w').write(xml)
    open(os.path.join(S, 'simulation', 'worlds', 'glass_panels_%s.yaml' % NAME), 'w').write('glass_panels: []\n'); print('wrote', out)
