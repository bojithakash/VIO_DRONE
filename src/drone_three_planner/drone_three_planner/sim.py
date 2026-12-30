"""Closed-loop simulation harness for the local planner (pure numpy): a point-mass vehicle that follows the planner's first commanded acceleration through a first-order
lag (`lag_s`, so tracking error is part of the test) with hard physical limits. Not a model of the real drone: it exists to test the planner's logic and safety invariants."""
import numpy as np


def simulate(planner, field, ref, p0, v0, yaw0=0.0, T=10.0, dt=0.05, lag_s=0.12, v_cap=3.0, dyn_fn=None, cap_fn=None, true_dist=None, stop_on_goal=True, v_noise=0.0, delay_steps=0, seed=0):
    """Returns dict of arrays: t, p, v, a, yaw, status, cap, plan_ms, min_true_dist (if true_dist(P)->distance given)."""
    p = np.asarray(p0, float).copy(); v = np.asarray(v0, float).copy(); a = np.zeros(3); yaw = yaw0
    log = {k: [] for k in ('t', 'p', 'v', 'a', 'yaw', 'status', 'cap', 'ms', 'dist', 'dyn_sep')}
    t = 0.0; rng = np.random.default_rng(seed); hist = []
    for _ in range(int(T / dt)):
        hist.append((p.copy(), v.copy())); ph, vh = hist[max(len(hist) - 1 - delay_steps, 0)]            # the planner sees a DELAYED, NOISY state
        cap = cap_fn(t) if cap_fn else v_cap
        dyn = dyn_fn(t) if dyn_fn else None
        r = planner.plan(field, ref, ph + 0.0, vh + rng.normal(0, v_noise, 3) if v_noise else vh, yaw, cap, dyn)
        a_cmd = r.accelerations[0]
        yaw = float(r.yaws[1])
        a = a + (a_cmd - a) * min(dt / max(lag_s, 1e-6), 1.0)
        v = v + a * dt
        p = p + v * dt
        t += dt
        log['t'].append(t); log['p'].append(p.copy()); log['v'].append(v.copy()); log['a'].append(a.copy()); log['yaw'].append(yaw); log['status'].append(r.status); log['cap'].append(cap); log['ms'].append(r.compute_ms)
        log['dist'].append(float(true_dist(p[None])[0]) if true_dist else np.nan)
        if dyn is not None and len(dyn['pos']):
            log['dyn_sep'].append(float(np.min(np.linalg.norm(p[None] - (dyn['pos'] + dyn['vel'] * dt), axis=1) - dyn['radius'])))      # dyn_fn returns the CURRENT object state; compare after this step
        else:
            log['dyn_sep'].append(np.inf)
        if stop_on_goal and r.status == 'GOAL_REACHED' and np.linalg.norm(v) < 0.25:
            break
    return {k: np.array(x) for k, x in log.items()}
