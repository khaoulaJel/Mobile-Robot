#!/usr/bin/env python3
"""P, PI, PD, PID and PID with pulses for the HEADING of OUR robot (wheel model fitted to its measurements), compared fairly.

Every structure: the same search method (random search, then two rounds of local refinement), the same number of trials, the
same training robots (the fitted model varied by +-20 %). The best few are chosen on separate validation robots, and the
winner of each structure is judged ONCE on test robots never used: the fitted robot itself, +-20 % and +-40 %.

    python3 pid_study.py [--random 600] [--refine 400] [--workers 14]       -> results/real_robot/pid_study.json
"""
import argparse
import json
import math
import os
import random
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
import robot_model as rm  # noqa: E402
import robot_test  # noqa: E402
from lab3_controllers.common import slew, wrap_angle  # noqa: E402
from lab3_controllers.servo import AxisServo  # noqa: E402

DT, HOLD = 0.05, 20.0
LOSS = {k.split('.', 1)[1]: v for k, v in robot_test.read_profile(robot_test.DEFAULT_PROFILE).items()
        if k.startswith('heading.dead')}
BASE = dict(kp=2.0, ki=0.0, lead=0.0, u_min=0.0, u_min_floor=0.0, u_min_cap=0.8, u_max=0.9, tol=0.008, accel=2.0,
            adapt=False, pulses=False, rate_filter=0.75, rest_rate=0.02)
CORE = dict(kp=(0.4, 6.0), u_max=(0.35, 1.0), tol=(0.003, 0.017), rate_filter=(0.4, 1.0), accel=(1.0, 6.0))
MIN = dict(u_min=(0.0, 0.5))
I = dict(ki=(0.02, 6.0))
D = dict(lead=(0.02, 0.8))
PULSE = dict(pulse_below=(0.05, 0.4), pulse_share=(0.4, 1.0), settle_min=(0.35, 0.9), rest_time=(0.15, 0.5), u_min=(0.26, 0.5))
FAMILIES = {                               # name: (searched coefficients, fixed settings)
    'P': (CORE, {}),
    'P + minimum command': ({**CORE, **MIN}, {}),
    'PI': ({**CORE, **I}, {}),
    'PI + minimum command': ({**CORE, **I, **MIN}, {}),
    'PD + minimum command': ({**CORE, **D, **MIN}, {}),
    'PID': ({**CORE, **I, **D}, {}),
    'PID + minimum command': ({**CORE, **I, **D, **MIN}, {}),
    'PD + pulses (present design)': ({**CORE, **D, **PULSE}, dict(pulses=True, **LOSS)),
    'PD + pulses + learning': ({**CORE, **D, **PULSE}, dict(pulses=True, adapt=True, u_min_floor=0.2, **LOSS)),
    'PID + pulses': ({**CORE, **I, **D, **PULSE}, dict(pulses=True, **LOSS)),
}


def robots(n, seed, spread):
    rng = random.Random(seed)
    model = rm.load()
    out = []
    for k in range(n):
        size = (90.0, 45.0, 120.0)[k % 3] if k % 2 else rng.uniform(8.0, 150.0)
        out.append((rm.vary(model, rng, spread) if spread else model, math.radians(size) * rng.choice((-1, 1)), rng.randrange(10**6)))
    return out


def run(params, case):
    """One turn: the controller sees the wheel odometry one period late, with a little noise (as measured: about 32 Hz)."""
    model, turn, seed = case
    rng = random.Random(seed)
    robot = rm.WheelRobot(model, rng=random.Random(seed + 1), jitter=0.025)
    servo = AxisServo(dict(params))
    state = (0.0, 0.0)
    errors, commands = [], []
    for _ in range(int(HOLD / DT)):
        th, w = state
        u = servo.update(wrap_angle(turn - (th + rng.gauss(0, 0.001))), w + rng.gauss(0, 0.01), DT)
        state = (robot.th, robot.w)
        robot.step(0.0, u)
        errors.append(math.degrees(wrap_angle(turn - robot.th)))
        commands.append(u)
    under = next((i * DT for i in range(len(errors) - 1, -1, -1) if abs(errors[i]) >= 1.0), -DT) + DT
    direction = 1.0 if turn > 0 else -1.0
    still_moving = max(errors[-100:]) - min(errors[-100:])           # does it keep hunting in the last 5 s?
    return dict(final=abs(errors[-1]), under=under, over=max(0.0, max(-direction * e for e in errors)), hunting=still_moving > 0.5)


def judge(params, cases):
    res = [run(params, c) for c in cases]
    finals = sorted(r['final'] for r in res)
    n = len(res)
    return dict(within1=sum(f < 1.0 for f in finals) / n, mean=sum(finals) / n, p95=finals[int(0.95 * n)], worst=finals[-1],
                time=sum(r['under'] for r in res) / n, over=sum(r['over'] for r in res) / n,
                hunting=sum(r['hunting'] for r in res) / n)


def score(s):
    return 30.0 * (1 - s['within1']) + 2.0 * s['mean'] + 0.5 * s['p95'] + 0.15 * s['time'] + 0.15 * s['over'] + 15.0 * s['hunting']


def make(space, fixed, rng, around=None, scale=0.0):
    p = dict(BASE, **fixed)
    if around is None:
        p.update({k: rng.uniform(*r) for k, r in space.items()})
    else:
        p.update(around)
        for k, (lo, hi) in space.items():
            if rng.random() < 0.4:
                p[k] = min(hi, max(lo, p[k] + rng.gauss(0.0, scale * (hi - lo))))
    return p


def _work(job):
    params, cases = job
    return score(judge(params, cases)), params


def tune(name, pool, n_random, n_refine):
    space, fixed = FAMILIES[name]
    rng = random.Random(sum(map(ord, name)))
    train = robots(24, 11, 0.2)
    ranked = sorted(pool.map(_work, [(make(space, fixed, rng), train) for _ in range(n_random)], chunksize=4), key=lambda x: x[0])
    for scale in (0.15, 0.06):
        parents = [p for _, p in ranked[:8]]
        jobs = [(make(space, fixed, rng, parents[i % 8], scale), train) for i in range(n_refine // 2)]
        ranked = sorted(ranked[:16] + pool.map(_work, jobs, chunksize=4), key=lambda x: x[0])
    checked = pool.map(_work, [(p, robots(120, 505, 0.2)) for _, p in ranked[:10]])
    return min(checked, key=lambda x: x[0])[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--random', type=int, default=600)
    ap.add_argument('--refine', type=int, default=400)
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 4) - 2))
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', '..', '..', 'results', 'real_robot', 'pid_study.json'))
    a = ap.parse_args()
    tests = {'fitted robot': robots(300, 1001, 0.0), 'varied +-20 %': robots(400, 1002, 0.2), 'varied +-40 %': robots(400, 1003, 0.4)}
    out = {'model': rm.load(), 'trials_per_structure': a.random + a.refine, 'results': {}}
    with Pool(a.workers) as pool:
        for name, (space, _) in FAMILIES.items():
            best = tune(name, pool, a.random, a.refine)
            res = {k: judge(best, v) for k, v in tests.items()}
            out['results'][name] = {'coefficients': {k: round(best[k], 4) for k in space}, 'test': res}
            print(f'\n{name}   coefficients: ' + ', '.join(f'{k}={best[k]:.3g}' for k in space))
            for label, s in res.items():
                print(f'   {label:14} final error mean {s["mean"]:5.2f}  p95 {s["p95"]:5.2f}  worst {s["worst"]:6.2f} deg | under 1 deg '
                      f'{100 * s["within1"]:5.1f}% | under 1 deg after {s["time"]:5.1f} s | overshoot {s["over"]:5.2f} | hunting {100 * s["hunting"]:4.1f}%',
                      flush=True)
            os.makedirs(os.path.dirname(a.out), exist_ok=True)
            with open(a.out, 'w') as f:
                json.dump(out, f, indent=1)
    print(f'\nsaved {os.path.abspath(a.out)}')


if __name__ == '__main__':
    main()
