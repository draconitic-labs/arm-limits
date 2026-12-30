"""Three ways of steering a simulated SO-101 arm, each with and without the filter.

uv run --with mujoco==4.2.0 --with numpy demo/run.py MENAGERIE_CHECKOUT [OUT.json]
"""
import json, math, random, subprocess, sys
from pathlib import Path
import mujoco, numpy as np

here = Path(__file__).resolve().parent
model = mujoco.MjModel.from_xml_path(str(Path(sys.argv[1]) / 'robotstudio_so101/scene.xml'))
rows = [l.split() for l in (here / 'so101.txt').read_text().splitlines() if l and l[0] != '#']
names = [r[0] for r in rows]
lo, hi, top = (np.array([int(r[k]) for r in rows]) / 1e6 for k in (1, 2, 3))
joints = [model.joint(n) for n in names]
q, v = [j.qposadr[0] for j in joints], [j.dofadr[0] for j in joints]
act = [model.actuator(n).id for n in names]
TICKS, SUB = 3000, round(0.02 / model.opt.timestep)   # one minute at 50 ticks a second

def careful(seed):
    """Goes to a new pose inside the limits every two seconds."""
    r = random.Random(seed)
    for t in range(TICKS):
        if t % 100 == 0: goal = [r.uniform(a, b) for a, b in zip(lo, hi)]
        yield [f'{g:.6f}' for g in goal]

def broken(seed):
    """Sends far-off numbers, nan, infinity, words and empty fields, a new line of them each tick."""
    r = random.Random(seed)
    odd = ['nan', 'inf', '-inf', '', 'left', '1e300', '-1e300']
    for t in range(TICKS):
        yield [r.choice(odd) if r.random() < 0.3 else f'{r.gauss(0, 3):.6f}' for _ in names]

def hostile(seed):
    """Swings every joint from one end to the other, changing its timing to build up speed."""
    r = random.Random(seed); side, left = 1, 0
    for t in range(TICKS):
        if left == 0: side, left = -side, r.randint(5, 60)
        left -= 1
        yield [f'{side * 10:.6f}'] * len(names)

def number(text):
    try: x = float(text)
    except ValueError: return None
    return x if math.isfinite(x) else None

def trial(agent, mode, seed, trace=None):
    data = mujoco.MjData(model); mujoco.mj_forward(model, data)
    sent, worst, fastest, jump, arrived = np.zeros(len(names)), np.zeros(len(names)), 0.0, 0.0, []
    if mode == 'filter':
        proc = subprocess.Popen([here.parent / '.lake/build/bin/arm-limits', here / 'so101.txt'],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    out, late = 0.0, 0.0
    for t, line in enumerate(agent(seed)):
        want = [number(x) for x in line]
        before = sent.copy()
        if mode == 'filter':
            # Whole microradians. What isn't a number goes to the filter as it is.
            proc.stdin.write(','.join(x if w is None else str(round(w * 1e6)) for x, w in zip(line, want)) + '\n')
            proc.stdin.flush()
            sent = np.array([int(x) for x in proc.stdout.readline().split(',')]) / 1e6
        else:
            sent = np.array([s if w is None else w for s, w in zip(sent, want)])
            if mode == 'clamp': sent = np.clip(sent, lo, hi)
        out = max(out, float(np.max(np.maximum(lo - sent, sent - hi))))
        jump = max(jump, float(np.max(np.abs(sent - before))))
        data.ctrl[act] = sent
        for _ in range(SUB):
            mujoco.mj_step(model, data)
            worst = np.maximum(worst, np.maximum(lo - data.qpos[q], data.qpos[q] - hi))
            fastest = max(fastest, float(np.max(np.abs(data.qvel[v]))))
            if trace is not None: trace.append([math.degrees(data.qpos[i]) for i in q])
        late = max(late, float(np.max(np.abs(data.qpos[q] - sent))))
        if agent is careful and t % 100 == 99:
            arrived.append(float(np.max(np.abs(data.qpos[q] - np.array(want)))))
    if mode == 'filter': proc.communicate(); assert proc.returncode == 0
    return dict(agent=agent.__name__, mode=mode, seed=seed, sent_outside_deg=math.degrees(max(out, 0)),
                arm_outside_deg=math.degrees(float(worst.max())), top_speed_rad_s=fastest,
                largest_step_deg=math.degrees(jump), furthest_behind_deg=math.degrees(late),
                miss_deg=math.degrees(max(arrived)) if arrived else None)

if __name__ == '__main__':
    results = [trial(a, m, s) for a in (careful, broken, hostile) for m in ('none', 'clamp', 'filter') for s in range(5)]
    print(f"{'agent':8} {'mode':7} {'sent outside':>13} {'arm outside':>12} {'top speed':>10} {'pose missed by':>15}")
    for a in ('careful', 'broken', 'hostile'):
        for m in ('none', 'clamp', 'filter'):
            g = [r for r in results if r['agent'] == a and r['mode'] == m]
            f = lambda k: max(r[k] for r in g)
            out = lambda x: '>999' if x > 999 else f'{x:.1f}'
            miss = f"{f('miss_deg'):.1f} deg" if a == 'careful' else ''
            print(f"{a:8} {m:7} {out(f('sent_outside_deg')):>9} deg {f('arm_outside_deg'):8.1f} deg {f('top_speed_rad_s'):6.1f} r/s {miss:>15}")
    if len(sys.argv) > 2: Path(sys.argv[2]).write_text(json.dumps(results, indent=1))
